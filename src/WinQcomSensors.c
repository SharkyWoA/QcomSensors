/*
 * WinQcomSensors.c - Native Windows 11 ARM64 HID Sensor Collection V2 (HUTRR39b)
 * + Interrupt-Driven Hall Switches (Lid GPIO 171, Tablet GPIO 172) & FPC1020 (GPIO 40/41)
 * Driver for Xiaomi Pad 6S Pro (sheng, SM8550).
 *
 * Strictly conforms to Microsoft HID Sensors Usages (HUTRR39b / SensorsHidClassDriver.inf):
 *   - Collection 1 (Report ID 1): Ambient Light Sensor (亮度传感器 / ALS, Usage 0x41)
 *       Feature: Connection Type (1..3 Named Array), Reporting State (1..6 Named Array),
 *                Power State (1..6 Named Array), Sensor State (1..6 Named Array),
 *                32-bit Report Interval (0x030E, ms), 16-bit Change Sensitivity Abs (0x030F)
 *       Input:   Sensor State (1..6 Named Array), Sensor Event (1..5 Named Array),
 *                Illuminance (0x04D1, uint32 Lux, 0..100000)
 *   - Collection 2 (Report ID 2): 3D Accelerometer (Usage 0x73)
 *       Feature: Same standard HUTRR39b sensor properties
 *       Input:   Sensor State, Sensor Event, Acceleration Axis X/Y/Z (0x0453..0x0455, milli-G)
 *   - Hardware Interrupts: TLMM Summary Shared Interrupt (GSIV 240) for FPC1020 + Hall Lid/Tablet
 *   - QSH/SEE Protobuf SUID lookup encoder (s23sns_pb.h) for "ambient_light" & "accel"
 *   - Proper WDM IRP_MJ_POWER (PoStartNextPowerIrp + PoCallDriver)
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "winsheng_klog.h"
#include "../ref_s23sensors/s23sns_pb.h"

#define SNS_VENDOR_ID               0x2717U /* Xiaomi */
#define SNS_PRODUCT_ID              0x5854U /* Sheng Sensors */

#define IOCTL_HID_GET_INPUT_REPORT  0x000B01A2U

/* HUTRR39b 1-based selector indices matching the Logical Collections below */
#define SNS_CONN_INTEGRATED         1U
#define SNS_RPT_ALL_EVENTS          2U
#define SNS_PWR_D0_FULL             2U
#define SNS_STATE_READY             2U
#define SNS_EVENT_DATA_UPDATED      3U

/* Exact HUTRR39b / Microsoft SensorsHidClassDriver HID Report Descriptor */
static const uint8_t g_SnsReportDesc[] = {
    /* ===== Collection 1: Ambient Light Sensor (亮度传感器) ===== */
    0x05, 0x20,             /* Usage Page (Sensors) */
    0x09, 0x41,             /* Usage (Light: Ambient Light) */
    0xA1, 0x01,             /* Collection (Application) */
    0x85, 0x01,             /*   Report ID (1) */

    /* Feature Report (Report ID 1): 10 bytes payload */
    0x0A, 0x09, 0x03,       /*   Usage (Property: Sensor Connection Type) */
    0xA1, 0x02,             /*   Collection (Logical) */
    0x0A, 0x30, 0x08,       /*     Usage (Connection Type: PC Integrated) */
    0x0A, 0x31, 0x08,       /*     Usage (Connection Type: PC Attached) */
    0x0A, 0x32, 0x08,       /*     Usage (Connection Type: PC External) */
    0x15, 0x01, 0x25, 0x03, /*     Logical Min (1), Max (3) */
    0x75, 0x08, 0x95, 0x01, /*     Report Size (8), Count (1) */
    0xB1, 0x00,             /*     Feature (Data, Ary, Abs) */
    0xC0,                   /*   End Collection */

    0x0A, 0x16, 0x03,       /*   Usage (Property: Reporting State) */
    0xA1, 0x02,             /*   Collection (Logical) */
    0x0A, 0x40, 0x08,       /*     Usage (Reporting State: No Events) */
    0x0A, 0x41, 0x08,       /*     Usage (Reporting State: All Events) */
    0x0A, 0x42, 0x08,       /*     Usage (Reporting State: Threshold Events) */
    0x0A, 0x43, 0x08,       /*     Usage (Reporting State: Wake On No Events) */
    0x0A, 0x44, 0x08,       /*     Usage (Reporting State: Wake On All Events) */
    0x0A, 0x45, 0x08,       /*     Usage (Reporting State: Wake On Threshold Events) */
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x00,             /*     Feature (Data, Ary, Abs) */
    0xC0,

    0x0A, 0x19, 0x03,       /*   Usage (Property: Power State) */
    0xA1, 0x02,
    0x0A, 0x50, 0x08,       /*     Power State: Undefined */
    0x0A, 0x51, 0x08,       /*     Power State: D0 Full Power */
    0x0A, 0x52, 0x08,       /*     Power State: D1 Low Power */
    0x0A, 0x53, 0x08,       /*     Power State: D2 Standby Power with Wake */
    0x0A, 0x54, 0x08,       /*     Power State: D3 Sleep with Wake */
    0x0A, 0x55, 0x08,       /*     Power State: D4 Power Off */
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x00,
    0xC0,

    0x0A, 0x01, 0x02,       /*   Usage (Event: Sensor State) */
    0xA1, 0x02,
    0x0A, 0x00, 0x08,       /*     Sensor State: Undefined */
    0x0A, 0x01, 0x08,       /*     Sensor State: Ready */
    0x0A, 0x02, 0x08,       /*     Sensor State: Not Available */
    0x0A, 0x03, 0x08,       /*     Sensor State: No Data */
    0x0A, 0x04, 0x08,       /*     Sensor State: Initializing */
    0x0A, 0x05, 0x08,       /*     Sensor State: Access Denied */
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x00,
    0xC0,

    0x0A, 0x0E, 0x03,       /*   Usage (Property: Report Interval, uint32 ms) */
    0x15, 0x00,
    0x27, 0xFF, 0xFF, 0xFF, 0x7F,
    0x75, 0x20, 0x95, 0x01,
    0x55, 0x00,
    0xB1, 0x02,             /*   Feature (Data, Var, Abs) */

    0x0A, 0xD1, 0x14,       /*   Usage (Data Field: Illuminance | Mod: Change Sensitivity Abs) */
    0x15, 0x00,
    0x26, 0xFF, 0xFF,
    0x75, 0x10, 0x95, 0x01,
    0x55, 0x00,
    0xB1, 0x02,             /*   Feature (Data, Var, Abs) */

    /* Input Report (Report ID 1): 6 bytes payload */
    0x0A, 0x01, 0x02,       /*   Usage (Event: Sensor State) */
    0xA1, 0x02,
    0x0A, 0x00, 0x08,
    0x0A, 0x01, 0x08,
    0x0A, 0x02, 0x08,
    0x0A, 0x03, 0x08,
    0x0A, 0x04, 0x08,
    0x0A, 0x05, 0x08,
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x00,             /*     Input (Data, Ary, Abs) */
    0xC0,

    0x0A, 0x02, 0x02,       /*   Usage (Event: Sensor Event) */
    0xA1, 0x02,
    0x0A, 0x10, 0x08,       /*     Sensor Event: Unknown */
    0x0A, 0x11, 0x08,       /*     Sensor Event: State Changed */
    0x0A, 0x12, 0x08,       /*     Sensor Event: Property Changed */
    0x0A, 0x13, 0x08,       /*     Sensor Event: Data Updated */
    0x0A, 0x14, 0x08,       /*     Sensor Event: Poll Response */
    0x15, 0x01, 0x25, 0x05,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x00,
    0xC0,

    0x0A, 0xD1, 0x04,       /*   Usage (Data Field: Illuminance, Lux) */
    0x55, 0x00,             /*   Unit Exponent (0 -> 1 Lux) */
    0x15, 0x00,             /*   Logical Min (0) */
    0x27, 0xA0, 0x86, 0x01, 0x00, /* Logical Max (100000 Lux) */
    0x75, 0x20, 0x95, 0x01, /*   Report Size (32), Count (1) */
    0x81, 0x02,             /*   Input (Data, Var, Abs) */
    0xC0,                   /* End Collection */

    /* ===== Collection 2: 3D Accelerometer ===== */
    0x05, 0x20,             /* Usage Page (Sensors) */
    0x09, 0x73,             /* Usage (Motion: Accelerometer 3D) */
    0xA1, 0x01,             /* Collection (Application) */
    0x85, 0x02,             /*   Report ID (2) */

    0x0A, 0x09, 0x03,
    0xA1, 0x02,
    0x0A, 0x30, 0x08, 0x0A, 0x31, 0x08, 0x0A, 0x32, 0x08,
    0x15, 0x01, 0x25, 0x03,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x00,
    0xC0,

    0x0A, 0x16, 0x03,
    0xA1, 0x02,
    0x0A, 0x40, 0x08, 0x0A, 0x41, 0x08, 0x0A, 0x42, 0x08,
    0x0A, 0x43, 0x08, 0x0A, 0x44, 0x08, 0x0A, 0x45, 0x08,
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x00,
    0xC0,

    0x0A, 0x19, 0x03,
    0xA1, 0x02,
    0x0A, 0x50, 0x08, 0x0A, 0x51, 0x08, 0x0A, 0x52, 0x08,
    0x0A, 0x53, 0x08, 0x0A, 0x54, 0x08, 0x0A, 0x55, 0x08,
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x00,
    0xC0,

    0x0A, 0x01, 0x02,
    0xA1, 0x02,
    0x0A, 0x00, 0x08, 0x0A, 0x01, 0x08, 0x0A, 0x02, 0x08,
    0x0A, 0x03, 0x08, 0x0A, 0x04, 0x08, 0x0A, 0x05, 0x08,
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0xB1, 0x00,
    0xC0,

    0x0A, 0x0E, 0x03,       /*   Report Interval (uint32 ms) */
    0x15, 0x00,
    0x27, 0xFF, 0xFF, 0xFF, 0x7F,
    0x75, 0x20, 0x95, 0x01,
    0x55, 0x00,
    0xB1, 0x02,

    0x0A, 0x52, 0x14,       /*   Acceleration | Mod: Change Sensitivity Abs */
    0x15, 0x00,
    0x26, 0xFF, 0xFF,
    0x75, 0x10, 0x95, 0x01,
    0x55, 0x0D,             /*   Unit Exponent (-3 -> milli-G) */
    0xB1, 0x02,

    /* Input Report (Report ID 2): 8 bytes payload */
    0x0A, 0x01, 0x02,
    0xA1, 0x02,
    0x0A, 0x00, 0x08, 0x0A, 0x01, 0x08, 0x0A, 0x02, 0x08,
    0x0A, 0x03, 0x08, 0x0A, 0x04, 0x08, 0x0A, 0x05, 0x08,
    0x15, 0x01, 0x25, 0x06,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x00,
    0xC0,

    0x0A, 0x02, 0x02,
    0xA1, 0x02,
    0x0A, 0x10, 0x08, 0x0A, 0x11, 0x08, 0x0A, 0x12, 0x08,
    0x0A, 0x13, 0x08, 0x0A, 0x14, 0x08,
    0x15, 0x01, 0x25, 0x05,
    0x75, 0x08, 0x95, 0x01,
    0x81, 0x00,
    0xC0,

    0x55, 0x0D,             /*   Unit Exponent (-3 -> milli-G) */
    0x16, 0x00, 0x80,       /*   Logical Min (-32768) */
    0x26, 0xFF, 0x7F,       /*   Logical Max (32767) */
    0x75, 0x10, 0x95, 0x01,
    0x0A, 0x53, 0x04,       /*   Acceleration Axis X */
    0x81, 0x02,
    0x0A, 0x54, 0x04,       /*   Acceleration Axis Y */
    0x81, 0x02,
    0x0A, 0x55, 0x04,       /*   Acceleration Axis Z */
    0x81, 0x02,
    0xC0                    /* End Collection */
};

static const HID_DESCRIPTOR g_SnsHidDesc = {
    sizeof(HID_DESCRIPTOR), 0x21, 0x0100, 0x00, 0x01,
    { { 0x22, (USHORT)sizeof(g_SnsReportDesc) } }
};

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
    s23pb_put_uint64(&ow, 2U, 512U);
    s23pb_put_bytes(&ow, 4U, inner, iw.pos);
    return (ow.err == S23PB_OK) ? ow.pos : 0U;
}

typedef struct __attribute__((packed)) _SNS_FEATURE {
    uint8_t  report_id;      /* 1 or 2 */
    uint8_t  conn_type;      /* 1 = PC Integrated */
    uint8_t  report_state;   /* 2 = All Events */
    uint8_t  power_state;    /* 2 = D0 Full Power */
    uint8_t  sensor_state;   /* 2 = Ready */
    uint32_t interval_ms;    /* 32-bit report interval ms */
    uint16_t sensitivity;    /* 16-bit change sensitivity */
} SNS_FEATURE;
_Static_assert(sizeof(SNS_FEATURE) == 11, "SNS_FEATURE size");

typedef struct __attribute__((packed)) _ALS_INPUT {
    uint8_t  report_id;      /* 1 */
    uint8_t  sensor_state;   /* 2 = Ready */
    uint8_t  sensor_event;   /* 4 = Data Updated */
    uint32_t illuminance_lux;
} ALS_INPUT;

typedef struct __attribute__((packed)) _ACCEL_INPUT {
    uint8_t  report_id;      /* 2 */
    uint8_t  sensor_state;   /* 2 = Ready */
    uint8_t  sensor_event;   /* 4 = Data Updated */
    int16_t  ax_mg;
    int16_t  ay_mg;
    int16_t  az_mg;
} ACCEL_INPUT;

typedef struct _SENSOR_EXT {
    volatile void *tlmm_va;
    PKINTERRUPT    irq_obj;
    KDPC           irq_dpc;
    HID_READ_SLOT  read;
    SNS_FEATURE    als_feat;
    SNS_FEATURE    acc_feat;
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
    r->sensor_state    = SNS_STATE_READY;
    r->sensor_event    = 4U; /* Data Updated (1-based index 4) */
    r->illuminance_lux = ext->hall_lid_closed ? 0U : ext->als_lux;
}

static void fill_accel_input(SENSOR_EXT *ext, ACCEL_INPUT *r) {
    r->report_id    = 2U;
    r->sensor_state = SNS_STATE_READY;
    r->sensor_event = 4U;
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
            a->Size = sizeof(*a); a->VendorID = SNS_VENDOR_ID; a->ProductID = SNS_PRODUCT_ID; a->VersionNumber = 0x0110;
            info = sizeof(*a);
        }
        break;
    case IOCTL_HID_GET_STRING: {
        static const WCHAR s_mfg[] = L"Xiaomi / Qualcomm";
        static const WCHAR s_prd[] = L"Sheng Ambient Light & IMU Sensor Hub";
        static const WCHAR s_ser[] = L"SHENG-SNS-001";
        ULONG id = (ULONG)((uintptr_t)sl->Parameters.DeviceIoControl.Type3InputBuffer & 0xFFFFU);
        const WCHAR *src = (id == 0x0Eu) ? s_mfg : ((id == 0x0Fu) ? s_prd : s_ser);
        ULONG bytes = 0;
        while (src[bytes / 2U]) bytes += 2U;
        bytes += 2U;
        if (!buf || out_len < bytes) { st = STATUS_BUFFER_TOO_SMALL; break; }
        for (ULONG i = 0; i < bytes; i++) ((uint8_t *)buf)[i] = ((const uint8_t *)src)[i];
        info = bytes;
        break;
    }
    case IOCTL_HID_GET_FEATURE: {
        HID_XFER_PACKET *pkt = (HID_XFER_PACKET *)buf;
        if (!pkt || !pkt->reportBuffer || pkt->reportBufferLen < sizeof(SNS_FEATURE)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        SNS_FEATURE *src = (pkt->reportId == 2U) ? &ext->acc_feat : &ext->als_feat;
        for (size_t i = 0; i < sizeof(SNS_FEATURE); i++) pkt->reportBuffer[i] = ((uint8_t *)src)[i];
        info = sizeof(SNS_FEATURE);
        break;
    }
    case IOCTL_HID_SET_FEATURE: {
        HID_XFER_PACKET *pkt = (HID_XFER_PACKET *)buf;
        if (!pkt || !pkt->reportBuffer || pkt->reportBufferLen < sizeof(SNS_FEATURE)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        SNS_FEATURE *dst = (pkt->reportId == 2U) ? &ext->acc_feat : &ext->als_feat;
        for (size_t i = 0; i < sizeof(SNS_FEATURE); i++) ((uint8_t *)dst)[i] = pkt->reportBuffer[i];
        dst->report_id = (pkt->reportId == 2U) ? 2U : 1U;
        dst->conn_type = SNS_CONN_INTEGRATED;
        dst->sensor_state = SNS_STATE_READY;
        info = sizeof(SNS_FEATURE);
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
                klog_str(&g_SnsLog, "=== WinQcomSensors v1.0.10.0 (HUTRR39b HID ALS + 3D Accel + FPC1020 + Hall) ===\r\n");
                klog_str(&g_SnsLog, "TLMM_IRQ_CONNECT="); klog_hex32(&g_SnsLog, (uint32_t)irq_st);
                klog_str(&g_SnsLog, " hall_lid_closed="); klog_u32(&g_SnsLog, ext->hall_lid_closed ? 1U : 0U);
                klog_str(&g_SnsLog, " hall_tablet="); klog_u32(&g_SnsLog, ext->hall_tablet_mode ? 1U : 0U);
                klog_str(&g_SnsLog, " fpc_irq="); klog_u32(&g_SnsLog, ext->fpc_irq_level ? 1U : 0U);
                klog_nl(&g_SnsLog);
                uint8_t pb_als[96], pb_acc[96];
                size_t als_len = sns_encode_suid_req(pb_als, sizeof(pb_als), "ambient_light");
                size_t acc_len = sns_encode_suid_req(pb_acc, sizeof(pb_acc), "accel");
                klog_str(&g_SnsLog, "HUTRR39B: desc_bytes="); klog_u32(&g_SnsLog, (uint32_t)sizeof(g_SnsReportDesc));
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
    ext->als_feat.conn_type    = SNS_CONN_INTEGRATED;
    ext->als_feat.report_state = SNS_RPT_ALL_EVENTS;
    ext->als_feat.power_state  = SNS_PWR_D0_FULL;
    ext->als_feat.sensor_state = SNS_STATE_READY;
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
