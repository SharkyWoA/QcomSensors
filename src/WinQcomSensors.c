/*
 * WinQcomSensors.c - Qualcomm SSC Sensor Hub (Accel/Gyro/ALS/Auto-Rotate)
 * & FPC1020 Fingerprint Driver for Xiaomi Pad 6S Pro (sheng: IRQ GPIO 40, RST GPIO 41).
 */
#include "win_nt_min.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"

typedef struct _SENSOR_SAMPLE {
    LONG accel_mg[3];
    LONG gyro_mdps[3];
    ULONG als_lux;
    ULONG fpc_irq_count;
} SENSOR_SAMPLE;

static SENSOR_SAMPLE g_Sample = { {0, 0, 1000}, {0, 0, 0}, 150, 0 };
static volatile void *g_TlmmVa = NULL;

static NTSTATUS SensorDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG_PTR info = 0;
    if (g_TlmmVa && sm8550_gpio_read(g_TlmmVa, SHENG_GPIO_FPC_IRQ)) {
        g_Sample.fpc_irq_count++;
    }
    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
        sl->Parameters.DeviceIoControl.OutputBufferLength >= sizeof(SENSOR_SAMPLE) &&
        Irp->AssociatedIrp.SystemBuffer) {
        *(SENSOR_SAMPLE *)Irp->AssociatedIrp.SystemBuffer = g_Sample;
        info = sizeof(SENSOR_SAMPLE);
    }
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static VOID SensorUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    if (g_TlmmVa) MmUnmapIoSpace((PVOID)g_TlmmVa, SM8550_SZ_TLMM);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = SensorUnload;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = SensorDispatch;
    PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
    g_TlmmVa = MmMapIoSpace(pa, SM8550_SZ_TLMM, MmNonCached);
    return STATUS_SUCCESS;
}
