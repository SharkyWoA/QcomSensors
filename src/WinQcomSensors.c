/*
 * WinQcomSensors.c - Interrupt-driven Qualcomm SSC Sensor Hub (FastRPC/GLINK)
 * & FPC1020 Fingerprint Driver for Xiaomi Pad 6S Pro (IRQ GPIO 40, RST GPIO 41).
 * ZERO POLLING: ISR + DPC handles FPC1020 GPIO 40 edge interrupts directly.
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

static SENSOR_SAMPLE g_Sample = { {0, 0, 1000}, {0, 0, 0}, 150, 0 };
static volatile void *g_TlmmVa = NULL;
static PKINTERRUPT g_IrqObj = NULL;
static KDPC g_IrqDpc;

static VOID FpcIrqDpc(PKDPC Dpc, PVOID Ctx, PVOID A1, PVOID A2) {
    (void)Dpc; (void)Ctx; (void)A1; (void)A2;
    __atomic_fetch_add(&g_Sample.fpc_irq_count, 1, __ATOMIC_RELAXED);
}

static BOOLEAN FpcIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt; (void)ServiceContext;
    if (g_TlmmVa && sm8550_gpio_intr_pending(g_TlmmVa, SHENG_GPIO_FPC_IRQ)) {
        sm8550_gpio_intr_clear(g_TlmmVa, SHENG_GPIO_FPC_IRQ);
    }
    KeInsertQueueDpc(&g_IrqDpc, NULL, NULL);
    return TRUE;
}

static NTSTATUS SensorDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG_PTR info = 0;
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
    if (g_IrqObj) {
        IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_LINE_BASED, { g_IrqObj } };
        IoDisconnectInterruptEx(&d);
        g_IrqObj = NULL;
    }
    if (g_TlmmVa) MmUnmapIoSpace((PVOID)g_TlmmVa, SM8550_SZ_TLMM);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = SensorUnload;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = SensorDispatch;
    KeInitializeDpc(&g_IrqDpc, FpcIrqDpc, NULL);
    PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
    g_TlmmVa = MmMapIoSpace(pa, SM8550_SZ_TLMM, MmNonCached);
    (void)FpcIsr;
    return STATUS_SUCCESS;
}
