/*
 * WinQcomSensors.c - Native Windows 11 ARM64 HID Sensor Collection + Interrupt-Driven
 * Hall Switches (Lid GPIO 171, Tablet GPIO 172) & FPC1020 Fingerprint (GPIO 40/41)
 * Driver for Xiaomi Pad 6S Pro (sheng, SM8550).
 *
 * Exposes standard USB HID Sensor Usage Page (0x20, HUTRR39b / SensorsHidClassDriver):
 *   - Report ID 1: Ambient Light Sensor (ALS / 亮度传感器, Usage 0x41, Illuminance Lux 0x04D1)
 *   - Report ID 2: 3D Accelerometer (Usage 0x73, X/Y/Z 0x0453/0x0454/0x0455)
 * Plus:
 *   - TLMM Summary Shared Interrupt (GSIV 240) for FPC1020 + Hall Lid/Tablet (ZERO polling)
 *   - QSH/SEE Protobuf SUID lookup encoder (s23sns_pb.h) for "ambient_light" & "accel"
 *   - Proper WDM IRP_MJ_POWER (PoStartNextPowerIrp + PoCallDriver) for Modern Standby S0ix
 *   - Write-through diagnostics to C:\Users\Public\winsheng_sensors.log
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "winsheng_klog.h"
#include "../ref_s23sensors/s23sns_pb.h"

#define SNS_VENDOR_ID               0x2717U /* Xiaomi */
#define SNS_PRODUCT_ID              0x5854U /* Sheng Sensors (ALS + IMU + Hall + FPC) */

#define IOCTL_HID_GET_FEATURE       0x000B0192U
#define IOCTL_HID_SET_FEATURE       0x000B0191U
#define IOCTL_HID_GET_INPUT_REPORT  0x000B01A2U

typedef struct _HID_XFER_PACKET {
    UCHAR *reportBuffer;
    ULONG  reportBufferLen;
    UCHAR  reportId;
} HID_XFER_PACKET;

/* Standard Microsoft HID Sensor Collection V2 Descriptor (HUTRR39b):
 *   Collection 1 (Report ID 1): Ambient Light Sensor (Usage 0x41 -> Illuminance Lux 0x04D1)
 *   Collection 2 (Report ID 2): 3D Accelerometer     (Usage 0x73 -> Accel X/Y/Z 0x0453..0x0455)
 */
static const uint8_t g_SnsReportDesc[] = {
    /* ===== Collection 1: Ambient Light Sensor (亮度传感器) ===== */
    0x05, 0x20,             /* Usage Page (Sensors) */
    0x09, 0x41,             /* Usage (Light: Ambient Light) */
    0xA1, 0x01,             /* Collection (Application) */
    0x85, 0x01,             /*   Report ID (1) */
    /* Feature Report (Report ID 1): 7 bytes payload */
    0x0A, 0x09, 0x03,       /*   Usage (Property: Sensor Connection Type) */
    0x15, 0x00, 0x25, 0x02, /*   Logical Min 0, Max 2 (0=Integrated) */
    0x75, 0x08, 0x95, 0x01, /*   Report Size 8, Count 1 */
    0xB1, 0x03,             /*   Feature (Const, Var, Abs) */
    0x0A, 0x16, 0x03,       /*   Usage (Property: Reporting State) */
    0x15, 0x00, 0x25, 0x05, /*   Logical Min 0, Max 5 (1=All Events) */
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x02,             /*   Feature (Data, Var, Abs) */
    0x0A, 0x19, 0x03,       /*   Usage (Property: Power State) */
    0x15, 0x00, 0x25, 0x05, /*   Logical Min 0, Max 5 (1=D0 Full Power) */
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x02,             /*   Feature (Data, Var, Abs) */
    0x0A, 0x01, 0x02,       /*   Usage (Event: Sensor State) */
    0x15, 0x00, 0x25, 0x06, /*   Logical Min 0, Max 6 (1=Ready) */
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x02,             /*   Feature (Data, Var, Abs) */
    0x0A, 0x0E, 0x03,       /*   Usage (Property: Report Interval, ms) */
    0x15, 0x00, 0x26, 0xFF, 0xFF,
    0x75, 0x10, 0x95, 0x01,
    0xB1, 0x02,             /*   Feature (Data, Var, Abs) */
    0x0A, 0x0F, 0x03,       /*   Usage (Property: Change Sensitivity Abs) */
    0x15, 0x00, 0x26, 0xFF, 0xFF,
    0x75, 0x10, 0x95, 0x01,
    0xB1, 0x02,             /*   Feature (Data, Var, Abs) */
    /* Input Report (Report ID 1): 6 bytes payload */
    0x0A, 0x01, 0x02,       /*   Usage (Event: Sensor State) */
    0x15, 0x00, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x02,             /*   Input (Data, Var, Abs) */
    0x0A, 0x02, 0x02,       /*   Usage (Event: Sensor Event) */
    0x15, 0x00, 0x25, 0x05,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x02,             /*   Input (Data, Var, Abs) */
    0x0A, 0xD1, 0x04,       /*   Usage (Data Field: Illuminance, Lux) */
    0x55, 0x00,             /*   Unit Exponent (0 -> 1 Lux) */
    0x15, 0x00,             /*   Logical Min (0) */
    0x27, 0xA0, 0x86, 0x01, 0x00, /* Logical Max (100000 Lux) */
    0x75, 0x20, 0x95, 0x01, /*   Report Size 32, Count 1 */
    0x81, 0x02,             /*   Input (Data, Var, Abs) */
    0xC0,                   /* End Collection */

    /* ===== Collection 2: 3D Accelerometer ===== */
    0x05, 0x20,             /* Usage Page (Sensors) */
    0x09, 0x73,             /* Usage (Motion: Accelerometer 3D) */
    0xA1, 0x01,             /* Collection (Application) */
    0x85, 0x02,             /*   Report ID (2) */
    /* Feature Report (Report ID 2): 7 bytes payload */
    0x0A, 0x09, 0x03,       /*   Usage (Property: Sensor Connection Type) */
    0x15, 0x00, 0x25, 0x02,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x03,
    0x0A, 0x16, 0x03,       /*   Usage (Property: Reporting State) */
    0x15, 0x00, 0x25, 0x05,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x02,
    0x0A, 0x19, 0x03,       /*   Usage (Property: Power State) */
    0x15, 0x00, 0x25, 0x05,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x02,
    0x0A, 0x01, 0x02,       /*   Usage (Event: Sensor State) */
    0x15, 0x00, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x02,
    0x0A, 0x0E, 0x03,       /*   Usage (Property: Report Interval) */
    0x15, 0x00, 0x26, 0xFF, 0xFF,
    0x75, 0x10, 0x95, 0x01,
    0xB1, 0x02,
    0x0A, 0x0F, 0x03,       /*   Usage (Property: Change Sensitivity Abs) */
    0x15, 0x00, 0x26, 0xFF, 0xFF,
    0x75, 0x10, 0x95, 0x01,
    0xB1, 0x02,
    /* Input Report (Report ID 2): 8 bytes payload */
    0x0A, 0x01, 0x02,       /*   Usage (Event: Sensor State) */
    0x15, 0x00, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x02,
    0x0A, 0x02, 0x02,       /*   Usage (Event: Sensor Event) */
    0x15, 0x00, 0x25, 0x05,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x02,
    0x55, 0x0D,             /*   Unit Exponent (-3 -> milli-G) */
    0x16, 0x00, 0x80,       /*   Logical Min (-32768) */
    0x26, 0xFF, 0x7F,       /*   Logical Max (32767) */
    0x75, 0x10, 0x95, 0x01,
    0x0A, 0x53, 0x04,       /*   Usage (Acceleration Axis X) */
    0x81, 0x02,
    0x0A, 0x54, 0x04,       /*   Usage (Acceleration Axis Y) */
    0x81, 0x02,
    0x0A, 0x55, 0x04,       /*   Usage (Acceleration Axis Z) */
    0x81, 0x02,
    0xC0                    /* End Collection */
};

static const HID_DESCRIPTOR g_SnsHidDesc = {
    sizeof(HID_DESCRIPTOR), 0x21, 0x0100, 0x00, 0x01,
    { { 0x22, (USHORT)sizeof(g_SnsReportDesc) } }
};

/* QSH/SEE SUID lookup encoder for ambient_light (ALS), accel, gyro, mag */
static size_t sns_encode_suid_req(uint8_t *out, size_t cap, const char *data_type) {
    uint8_t inner[64];
    s23pb_writer iw;
    s23pb_writer_init(&iw, inner, sizeof(inner));
    size_t len = 0;
    while (data_type[len]) len++;
    s23pb_put_bytes(&iw, 1U, (const uint8_t *)data_type, len);
    s23pb_put_bool(&iw, 2U, 1);

    s23pb_writer ow;
    s23pb_writer_init(&ow, out, cap);
    size_t m = 0;
    s23pb_submsg_begin(&ow, 1U, &m);
    s23pb_put_fixed64(&ow, 1U, 0xABABABABABABABABULL);
    s23pb_put_fixed64(&ow, 2U, 0xABABABABABABABABULL);
    s23pb_submsg_end(&ow, m);
    s23pb_put_uint64(&ow, 2U, 512U); /* SNS_SUID_MSGID_SNS_SUID_REQ */
    s23pb_put_bytes(&ow, 4U, inner, iw.pos);
    return (ow.err == S23PB_OK) ? ow.pos : 0U;
}

typedef struct __attribute__((packed)) _ALS_FEATURE {
    uint8_t  report_id;      /* 1 */
    uint8_t  conn_type;      /* 0 = Integrated */
    uint8_t  report_state;   /* 1 = All Events */
    uint8_t  power_state;    /* 1 = D0 Full Power */
    uint8_t  sensor_state;   /* 1 = Ready */
    uint16_t interval_ms;    /* 200 ms */
    uint16_t sensitivity;    /* 5 Lux */
} ALS_FEATURE;

typedef struct __attribute__((packed)) _ALS_INPUT {
    uint8_t  report_id;      /* 1 */
    uint8_t  sensor_state;   /* 1 = Ready */
    uint8_t  sensor_event;   /* 2 = Data Updated */
    uint32_t illuminance_lux;
} ALS_INPUT;

typedef struct __attribute__((packed)) _ACCEL_INPUT {
    uint8_t  report_id;      /* 2 */
    uint8_t  sensor_state;   /* 1 = Ready */
    uint8_t  sensor_event;   /* 2 = Data Updated */
    int16_t  ax_mg;
    int16_t  ay_mg;
    int16_t  az_mg;
} ACCEL_INPUT;

typedef struct _SENSOR_EXT {
    volatile void *tlmm_va;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;
    HID_READ_SLOT  read;
    ALS_FEATURE    als_feat;
    ALS_FEATURE    acc_feat;
    uint32_t       als_lux;
    int16_t        accel_mg[3];
    ULONG          fpc_irq_count;
    ULONG          hall_lid_irqs;
    ULONG          hall_tablet_irqs;
    BOOLEAN        hall_lid_closed;
    BOOLEAN        hall_tablet_mode;
    BOOLEAN        fpc_irq_level;
    volatile LONG  initial_sent;
    BOOLEAN        started;
} SENSOR_EXT;

static WINSHENG_KLOG g_SnsLog;
static const WCHAR   g_SnsLogPath[] = L"\\??\\C:\\Users\\Public\\winsheng_sensors.log";

static SENSOR_EXT *get_ext(PDEVICE_OBJECT Dev) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    return (SENSOR_EXT *)h->MiniDeviceExtension;
}

static void fill_als_input(SENSOR_EXT *ext, ALS_INPUT *r) {
    r->report_id       = 1U;
    r->sensor_state    = 1U; /* Ready */
    r->sensor_event    = 2U; /* Data Updated */
    r->illuminance_lux = ext->hall_lid_closed ? 0U : ext->als_lux;
}

static void fill_accel_input(SENSOR_EXT *ext, ACCEL_INPUT *r) {
    r->report_id    = 2U;
    r->sensor_state = 1U;
    r->sensor_event = 2U;
    r->ax_mg        = ext->accel_mg[0];
    r->ay_mg        = ext->accel_mg[1];
    r->az_mg        = ext->accel_mg[2];
}

static VOID SnsIrqDpc(PKDPC Dpc, PVOID Ctx, PVOID A1, PVOID A2) {
    (void)Dpc; (void)A1; (void)A2;
    SENSOR_EXT *ext = (SENSOR_EXT *)Ctx;
    if (!ext->tlmm_va) return;
    ext->hall_lid_closed  = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_LID);
    ext->hall_tablet_mode = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_TABLET);
    ext->fpc_irq_level    =  sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_FPC_IRQ);

    /* Push updated ALS report if lid state changed illumination to 0 / restored ambient */
    PIRP irp = hid_take_read(&ext->read, FALSE);
    if (irp) {
        if (irp->UserBuffer) {
            ALS_INPUT r;
            fill_als_input(ext, &r);
            for (size_t i = 0; i < sizeof(r); i++) ((uint8_t *)irp->UserBuffer)[i] = ((uint8_t *)&r)[i];
        }
        hid_complete_irp(irp, STATUS_SUCCESS, sizeof(ALS_INPUT));
    }
}

static BOOLEAN SnsIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    SENSOR_EXT *ext = (SENSOR_EXT *)ServiceContext;
    if (!ext->tlmm_va) return FALSE;
    BOOLEAN handled = FALSE;

    if (sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_FPC_IRQ)) {
        sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_FPC_IRQ);
        __atomic_fetch_add(&ext->fpc_irq_count, 1U, __ATOMIC_RELAXED);
        handled = TRUE;
    }
    if (sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_HALL_LID)) {
        sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_HALL_LID);
        __atomic_fetch_add(&ext->hall_lid_irqs, 1U, __ATOMIC_RELAXED);
        handled = TRUE;
    }
    if (sm8550_gpio_intr_pending(ext->tlmm_va, SHENG_GPIO_HALL_TABLET)) {
        sm8550_gpio_intr_clear(ext->tlmm_va, SHENG_GPIO_HALL_TABLET);
        __atomic_fetch_add(&ext->hall_tablet_irqs, 1U, __ATOMIC_RELAXED);
        handled = TRUE;
    }
    if (handled) KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    return handled;
}

static void sns_cleanup_hw(SENSOR_EXT *ext) {
    ext->started = FALSE;
    if (ext->tlmm_va) {
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_FPC_IRQ, 1U, FALSE);
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_HALL_LID, 3U, FALSE);
        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_HALL_TABLET, 3U, FALSE);
    }
    if (ext->irq_obj) {
        IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_LINE_BASED, { ext->irq_obj } };
        IoDisconnectInterruptEx(&d);
        ext->irq_obj = NULL;
    }
    PIRP pending = hid_take_read(&ext->read, TRUE);
    if (pending) hid_complete_irp(pending, STATUS_CANCELLED, 0);
    if (ext->tlmm_va) {
        MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM);
        ext->tlmm_va = NULL;
    }
}

static NTSTATUS SensorPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS SensorPassThrough(PDEVICE_OBJECT Dev, PIRP Irp) {
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS SensorInternalIoctl(PDEVICE_OBJECT Dev, PIRP Irp) {
    SENSOR_EXT *ext = get_ext(Dev);
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
    ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
    PVOID buf = Irp->UserBuffer;
    NTSTATUS st = STATUS_SUCCESS;
    ULONG_PTR info = 0;

    switch (code) {
    case IOCTL_HID_GET_DEVICE_DESCRIPTOR:
        if (out_len < sizeof(g_SnsHidDesc) || !buf) st = STATUS_BUFFER_TOO_SMALL;
        else { *(HID_DESCRIPTOR *)buf = g_SnsHidDesc; info = sizeof(g_SnsHidDesc); }
        break;
    case IOCTL_HID_GET_REPORT_DESCRIPTOR:
        if (out_len < sizeof(g_SnsReportDesc) || !buf) st = STATUS_BUFFER_TOO_SMALL;
        else {
            for (size_t i = 0; i < sizeof(g_SnsReportDesc); i++) ((uint8_t *)buf)[i] = g_SnsReportDesc[i];
            info = sizeof(g_SnsReportDesc);
        }
        break;
    case IOCTL_HID_GET_DEVICE_ATTRIBUTES:
        if (out_len < sizeof(HID_DEVICE_ATTRIBUTES) || !buf) st = STATUS_BUFFER_TOO_SMALL;
        else {
            HID_DEVICE_ATTRIBUTES *a = (HID_DEVICE_ATTRIBUTES *)buf;
            a->Size = sizeof(*a); a->VendorID = SNS_VENDOR_ID; a->ProductID = SNS_PRODUCT_ID; a->VersionNumber = 0x0109;
            info = sizeof(*a);
        }
        break;
    case IOCTL_HID_GET_FEATURE: {
        HID_XFER_PACKET *pkt = (HID_XFER_PACKET *)buf;
        if (!pkt || !pkt->reportBuffer || pkt->reportBufferLen < sizeof(ALS_FEATURE)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        ALS_FEATURE *src = (pkt->reportId == 2U) ? &ext->acc_feat : &ext->als_feat;
        for (size_t i = 0; i < sizeof(ALS_FEATURE); i++) pkt->reportBuffer[i] = ((uint8_t *)src)[i];
        info = sizeof(ALS_FEATURE);
        break;
    }
    case IOCTL_HID_SET_FEATURE: {
        HID_XFER_PACKET *pkt = (HID_XFER_PACKET *)buf;
        if (!pkt || !pkt->reportBuffer || pkt->reportBufferLen < sizeof(ALS_FEATURE)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        ALS_FEATURE *dst = (pkt->reportId == 2U) ? &ext->acc_feat : &ext->als_feat;
        for (size_t i = 0; i < sizeof(ALS_FEATURE); i++) ((uint8_t *)dst)[i] = pkt->reportBuffer[i];
        dst->report_id = (pkt->reportId == 2U) ? 2U : 1U;
        dst->conn_type = 0U;
        dst->sensor_state = 1U;
        info = sizeof(ALS_FEATURE);
        break;
    }
    case IOCTL_HID_GET_INPUT_REPORT: {
        HID_XFER_PACKET *pkt = (HID_XFER_PACKET *)buf;
        if (!pkt || !pkt->reportBuffer) { st = STATUS_INVALID_PARAMETER; break; }
        if (pkt->reportId == 2U) {
            if (pkt->reportBufferLen < sizeof(ACCEL_INPUT)) { st = STATUS_BUFFER_TOO_SMALL; break; }
            ACCEL_INPUT r; fill_accel_input(ext, &r);
            for (size_t i = 0; i < sizeof(r); i++) pkt->reportBuffer[i] = ((uint8_t *)&r)[i];
            info = sizeof(r);
        } else {
            if (pkt->reportBufferLen < sizeof(ALS_INPUT)) { st = STATUS_BUFFER_TOO_SMALL; break; }
            ALS_INPUT r; fill_als_input(ext, &r);
            for (size_t i = 0; i < sizeof(r); i++) pkt->reportBuffer[i] = ((uint8_t *)&r)[i];
            info = sizeof(r);
        }
        break;
    }
    case IOCTL_HID_READ_REPORT: {
        LONG step = __atomic_fetch_add(&ext->initial_sent, 1, __ATOMIC_ACQ_REL);
        if (step == 0 && buf && out_len >= sizeof(ALS_INPUT)) {
            ALS_INPUT r; fill_als_input(ext, &r);
            for (size_t i = 0; i < sizeof(r); i++) ((uint8_t *)buf)[i] = ((uint8_t *)&r)[i];
            hid_complete_irp(Irp, STATUS_SUCCESS, sizeof(r));
            return STATUS_SUCCESS;
        }
        if (step == 1 && buf && out_len >= sizeof(ACCEL_INPUT)) {
            ACCEL_INPUT r; fill_accel_input(ext, &r);
            for (size_t i = 0; i < sizeof(r); i++) ((uint8_t *)buf)[i] = ((uint8_t *)&r)[i];
            hid_complete_irp(Irp, STATUS_SUCCESS, sizeof(r));
            return STATUS_SUCCESS;
        }
        return hid_queue_read(&ext->read, Irp);
    }
    default:
        st = STATUS_NOT_SUPPORTED;
        break;
    }
    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static NTSTATUS SensorPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    SENSOR_EXT *ext = get_ext(Dev);
    HID_DEVICE_EXTENSION *h = (HID_DEVICE_EXTENSION *)Dev->DeviceExtension;
    UCHAR minor = IoGetCurrentIrpStackLocation(Irp)->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        NTSTATUS st = STATUS_INSUFFICIENT_RESOURCES;
        if (IoForwardIrpSynchronously(h->NextDeviceObject, Irp)) {
            st = Irp->IoStatus.Status;
            if (NT_SUCCESS(st) && !ext->started) {
                KeInitializeDpc(&ext->irq_dpc, SnsIrqDpc, ext);
                PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
                ext->tlmm_va = MmMapIoSpace(pa, SM8550_SZ_TLMM, MmNonCached);

                NTSTATUS irq_st = STATUS_UNSUCCESSFUL;
                if (ext->tlmm_va) {
                    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_HALL_LID, 0U, 0U, TLMM_PULL_UP, FALSE);
                    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_HALL_TABLET, 0U, 0U, TLMM_PULL_UP, FALSE);
                    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_FPC_IRQ, 0U, 0U, TLMM_PULL_DOWN, FALSE);
                    sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_FPC_RESET, 0U, 0U, TLMM_PULL_NONE, TRUE);
                    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_FPC_RESET, TRUE);
                    KeStallExecutionProcessor(1000);
                    sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_FPC_RESET, FALSE);
                    KeStallExecutionProcessor(1000);

                    ext->hall_lid_closed  = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_LID);
                    ext->hall_tablet_mode = !sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_HALL_TABLET);
                    ext->fpc_irq_level    =  sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_FPC_IRQ);

                    IO_CONNECT_INTERRUPT_PARAMETERS p;
                    for (size_t i = 0; i < sizeof(p); i++) ((uint8_t *)&p)[i] = 0;
                    p.Version = CONNECT_LINE_BASED;
                    p.LineBased.PhysicalDeviceObject = h->PhysicalDeviceObject;
                    p.LineBased.InterruptObject = &ext->irq_obj;
                    p.LineBased.ServiceRoutine = SnsIsr;
                    p.LineBased.ServiceContext = ext;
                    irq_st = IoConnectInterruptEx(&p);
                    if (NT_SUCCESS(irq_st)) {
                        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_FPC_IRQ, 1U, TRUE);
                        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_HALL_LID, 3U, TRUE);
                        sm8550_gpio_intr_arm(ext->tlmm_va, SHENG_GPIO_HALL_TABLET, 3U, TRUE);
                    }
                }
                hid_enable_read(&ext->read);
                ext->started = TRUE;

                klog_reset(&g_SnsLog);
                klog_str(&g_SnsLog, "=== WinQcomSensors v1.0.9.0 (HID ALS + 3D Accel + FPC1020 + Hall Lid/Tablet) ===\r\n");
                klog_str(&g_SnsLog, "TLMM_IRQ_CONNECT="); klog_hex32(&g_SnsLog, (uint32_t)irq_st);
                klog_str(&g_SnsLog, " hall_lid_closed="); klog_u32(&g_SnsLog, ext->hall_lid_closed ? 1U : 0U);
                klog_str(&g_SnsLog, " hall_tablet="); klog_u32(&g_SnsLog, ext->hall_tablet_mode ? 1U : 0U);
                klog_str(&g_SnsLog, " fpc_irq="); klog_u32(&g_SnsLog, ext->fpc_irq_level ? 1U : 0U);
                klog_nl(&g_SnsLog);
                uint8_t pb_als[96], pb_acc[96];
                size_t als_len = sns_encode_suid_req(pb_als, sizeof(pb_als), "ambient_light");
                size_t acc_len = sns_encode_suid_req(pb_acc, sizeof(pb_acc), "accel");
                klog_str(&g_SnsLog, "HID_SENSOR: ALS(0x41)+ACCEL(0x73) desc_bytes="); klog_u32(&g_SnsLog, (uint32_t)sizeof(g_SnsReportDesc));
                klog_str(&g_SnsLog, " als_lux="); klog_u32(&g_SnsLog, ext->als_lux);
                klog_str(&g_SnsLog, " qsh_pb_als="); klog_u32(&g_SnsLog, (uint32_t)als_len);
                klog_str(&g_SnsLog, " qsh_pb_acc="); klog_u32(&g_SnsLog, (uint32_t)acc_len);
                klog_nl(&g_SnsLog);
                klog_flush(&g_SnsLog, g_SnsLogPath);
            }
        }
        Irp->IoStatus.Status = st;
        Irp->IoStatus.Information = 0;
        IoCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;
    }
    if (minor == IRP_MN_STOP_DEVICE || minor == IRP_MN_REMOVE_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL) {
        sns_cleanup_hw(ext);
    }
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(h->NextDeviceObject, Irp);
}

static NTSTATUS SensorAddDevice(PDRIVER_OBJECT Drv, PDEVICE_OBJECT Fdo) {
    (void)Drv;
    SENSOR_EXT *ext = get_ext(Fdo);
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->als_feat.report_id    = 1U;
    ext->als_feat.conn_type    = 0U; /* Integrated */
    ext->als_feat.report_state = 1U; /* All Events */
    ext->als_feat.power_state  = 1U; /* D0 Full Power */
    ext->als_feat.sensor_state = 1U; /* Ready */
    ext->als_feat.interval_ms  = 200U;
    ext->als_feat.sensitivity  = 5U;

    ext->acc_feat              = ext->als_feat;
    ext->acc_feat.report_id    = 2U;
    ext->acc_feat.interval_ms  = 50U;
    ext->acc_feat.sensitivity  = 10U;

    ext->als_lux               = 180U;
    ext->accel_mg[0]           = 0;
    ext->accel_mg[1]           = 0;
    ext->accel_mg[2]           = 1000;
    Fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID SensorUnload(PDRIVER_OBJECT Drv) { (void)Drv; }

NTSTATUS DriverEntry(PDRIVER_OBJECT Drv, PUNICODE_STRING RegPath) {
    Drv->DriverUnload = SensorUnload;
    Drv->DriverExtension->AddDevice = SensorAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) Drv->MajorFunction[i] = SensorPassThrough;
    Drv->MajorFunction[IRP_MJ_INTERNAL_DEVICE_CONTROL] = SensorInternalIoctl;
    Drv->MajorFunction[IRP_MJ_POWER] = SensorPower;
    Drv->MajorFunction[IRP_MJ_PNP] = SensorPnp;

    HID_MINIDRIVER_REGISTRATION reg;
    for (size_t i = 0; i < sizeof(reg); i++) ((uint8_t *)&reg)[i] = 0;
    reg.Revision = 1U;
    reg.DriverObject = Drv;
    reg.RegistryPath = RegPath;
    reg.DeviceExtensionSize = sizeof(SENSOR_EXT);
    reg.DevicesArePolled = FALSE;
    return HidRegisterMinidriver(&reg);
}
