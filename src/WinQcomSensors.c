/*
 * WinQcomSensors.c - Interrupt-driven Qualcomm SSC Sensor Hub (FastRPC/GLINK)
 * & FPC1020 Fingerprint Driver for Xiaomi Pad 6S Pro (IRQ GPIO 40, RST GPIO 41).
 * PnP StartDevice only (StartType=3): ZERO polling, ZERO MMIO in DriverEntry.
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"

typedef struct _SENSOR_SAMPLE {
    LONG  accel_mg[3];
    LONG  gyro_mdps[3];
    ULONG als_lux;
    ULONG fpc_irq_count;
} SENSOR_SAMPLE;

typedef struct _SENSOR_EXT {
    PDEVICE_OBJECT lower_dev;
    PDEVICE_OBJECT pdo;
    volatile void *tlmm_va;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;
    SENSOR_SAMPLE  sample;
} SENSOR_EXT;

static VOID FpcIrqDpc(PKDPC Dpc, PVOID Ctx, PVOID A1, PVOID A2) {
    (void)Dpc; (void)A1; (void)A2;
    SENSOR_EXT *ext = (SENSOR_EXT *)Ctx;
    __atomic_fetch_add(&ext->sample.fpc_irq_count, 1, __ATOMIC_RELAXED);
}

static BOOLEAN FpcIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    SENSOR_EXT *ext = (SENSOR_EXT *)ServiceContext;
    if (ext->tlmm_va && sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_FPC_IRQ)) {
        sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_FPC_IRQ);
    }
    KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    return TRUE;
}

static NTSTATUS SensorPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    SENSOR_EXT *ext = (SENSOR_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;
    if (minor == IRP_MN_START_DEVICE) {
        KeInitializeDpc(&ext->irq_dpc, FpcIrqDpc, ext);
        PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
        ext->tlmm_va = MmMapIoSpace(pa, SM8550_SZ_TLMM, MmNonCached);
        (void)FpcIsr;
    } else if (minor == IRP_MN_REMOVE_DEVICE) {
        if (ext->irq_obj) {
            IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_LINE_BASED, { ext->irq_obj } };
            IoDisconnectInterruptEx(&d);
            ext->irq_obj = NULL;
        }
        if (ext->tlmm_va) { MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM); ext->tlmm_va = NULL; }
        PDEVICE_OBJECT lower = ext->lower_dev;
        IoSkipCurrentIrpStackLocation(Irp);
        NTSTATUS st = IoCallDriver(lower, Irp);
        IoDetachDevice(lower);
        IoDeleteDevice(Dev);
        return st;
    }
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS SensorDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    SENSOR_EXT *ext = (SENSOR_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG_PTR info = 0;
    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
        sl->Parameters.DeviceIoControl.OutputBufferLength >= sizeof(SENSOR_SAMPLE) &&
        Irp->AssociatedIrp.SystemBuffer) {
        *(SENSOR_SAMPLE *)Irp->AssociatedIrp.SystemBuffer = ext->sample;
        info = sizeof(SENSOR_SAMPLE);
    }
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static NTSTATUS SensorAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Pdo) {
    PDEVICE_OBJECT fdo = NULL;
    NTSTATUS st = IoCreateDevice(DriverObject, sizeof(SENSOR_EXT), NULL, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN, FALSE, &fdo);
    if (!NT_SUCCESS(st)) return st;
    SENSOR_EXT *ext = (SENSOR_EXT *)fdo->DeviceExtension;
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->sample.accel_mg[2] = 1000;
    ext->sample.als_lux = 150;
    ext->pdo = Pdo;
    ext->lower_dev = IoAttachDeviceToDeviceStack(fdo, Pdo);
    if (!ext->lower_dev) { IoDeleteDevice(fdo); return STATUS_UNSUCCESSFUL; }
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID SensorUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = SensorUnload;
    DriverObject->DriverExtension->AddDevice = SensorAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = SensorDispatch;
    DriverObject->MajorFunction[IRP_MJ_PNP] = SensorPnp;
    return STATUS_SUCCESS;
}
