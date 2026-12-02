/*
 * sns_adsp_hw.c - Interrupt-driven SM8550 ADSP PIL + SMEM/SMP2P/GLink "IPCRTR" +
 * QRTR/servreg_locator (0x40) + QSH Ambient Light Sensor (SNS_CLIENT_SVC 400) engine.
 *
 * ZERO polling: woken exclusively by IPCC GIC_SPI 229 (GSIV 0x105) hardware interrupts.
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "winsheng_klog.h"
#include "qcom_adsp/QcomSmem.h"
#include "qcom_adsp/QcomSmp2p.h"
#include "qcom_adsp/QcomGlink.h"
#include "qcom_adsp/QcomRpmh.h"
#include "qcom_adsp/QcomScm.h"
#include "sns_als_engine.h"
#include "qcom_fastrpc_proto.h"
#include "qcom_fastrpc_listener.h"
#include "qcom_tftp_qrtr.h"

#define PA_SMEM              0x81D00000ULL
#define SZ_SMEM              0x00200000U
#define PA_TCSR_MUTEX3       0x01F43000ULL
#define PA_IPCC              0x00408000ULL
#define PA_AOSS_QMP          0x0C300000ULL
#define PA_APPS_RSC          0x17A20000ULL
#define SZ_APPS_RSC          0x00010000U
#define PA_CMD_DB            0x81C60000ULL
#define SZ_CMD_DB            0x00020000U

#define PA_ADSP_DTB_CARVE    0x9E980000ULL
#define SZ_ADSP_DTB_CARVE    0x00080000U
#define PA_ADSP_CARVE        0x9EA00000ULL
#define SZ_ADSP_CARVE        0x04680000U
#define PAS_ADSP_DTB         36U
#define PAS_ADSP             1U

#define SMEM_REMOTE_ADSP     2U
#define SMEM_ITEM_SMP2P_IN   443U
#define SMEM_ITEM_SMP2P_OUT  429U
#define SMEM_ITEM_GLINK_DESC 478U
#define SMEM_ITEM_GLINK_TX   479U
#define SMEM_ITEM_GLINK_RX   480U
#define GLINK_FIFO_BYTES     0x4000U

#define EV_SMP2P             (1U << 0)
#define EV_GLINK             (1U << 1)
#define EV_AOP               (1U << 2)
#define EV_STOP              (1U << 3)

#define SNS_POOL_TAG         0x534E5357U /* 'WSNS' */

/* Callbacks into WinQcomSensors.c */
extern void SnsNotifyLiveAlsLux(void *owner_ext, uint32_t lux, uint32_t acc);
extern WINSHENG_KLOG *SnsGetLog(void);
extern void SnsFlushLog(void);

typedef struct _SNS_ADSP_CTX {
    void           *owner_ext;
    volatile uint8_t *smem_va;
    volatile uint8_t *mutex_va;
    volatile uint8_t *ipcc_va;
    volatile uint8_t *aoss_va;
    volatile uint8_t *rsc_va;

    PKINTERRUPT     ipcc_irq_obj;
    KDPC            ipcc_dpc;
    KEVENT          ipcc_evt;
    PCALLBACK_OBJECT owner_cb_obj;
    PVOID           owner_cb_reg;
    volatile LONG   ev_bits;
    volatile LONG   stop_req;
    ULONG           ipcc_irq_cnt;
    PVOID           thread_obj;

    QcomSmem          smem;
    QcomSmemPartition part;
    QcomSmp2p         smp2p;
    QcomGlink         glink;
    QcomGlinkChannel *ipcrtr_ch;
    QcomGlinkChannel *fastrpc_ch;
    uint8_t          *fastrpc_dma_va;
    uint64_t          fastrpc_dma_pa;
    uint8_t          *fastrpc_heap_va;
    uint64_t          fastrpc_heap_pa;
    uint8_t           fastrpc_rx[4 * 256];
    uint8_t           fastrpc_tx_pending;
    uint8_t           fastrpc_stage; /* 0=idle, 1=attach_root, 2=wait_pd, 4=attach_sns, 5=open_lis, 6=init2, 7=open_def, 8=reg_def, 9=next2 */
    uint32_t          fastrpc_out0_off;
    uint32_t          fastrpc_outbuf_off;
    uint32_t          fastrpc_h_lis;
    uint32_t          fastrpc_h_def;
    QCOM_FASTRPC_MSG  fastrpc_msg;
    QCOM_FASTRPC_LISTENER flis;
    uint32_t          flis_logs;
    SNS_ALS_ENGINE    als_eng;
    QCOM_TFTP_SERVER  tftp;
    QcomRscLayout     rsc_layout;
    QcomRpmhResource  xo_res, lcx_res, lmx_res, ldob1_res;
    BOOLEAN           has_xo, has_rails, has_ldob1;
    BOOLEAN           placed_proxy_votes;
    BOOLEAN           handed_over;
    BOOLEAN           glink_ready;
    uint32_t          lux_logs;
    uint32_t          tftp_logs;

    /* 16 x 1200B GLink RX intent storage + 64-slot TX queue (supports TFTP-over-QRTR 512B blocks) */
    uint8_t           rx_intents[16 * 1200];
    uint8_t           tx_q[64][1200];
    uint32_t          tx_len[64];
    uint32_t          tx_head, tx_count;
} SNS_ADSP_CTX;

/* Freestanding memset/memcpy for clang struct zero-init lowering */
void *memset(void *dst, int v, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0; i < n; i++) p[i] = (uint8_t)v;
    return dst;
}
void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst; const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0; i < n; i++) d[i] = s[i];
    return dst;
}

static inline uint32_t rd32(volatile uint8_t *base, uint32_t off) {
    return *(volatile uint32_t *)(base + off);
}
static inline void wr32(volatile uint8_t *base, uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
static inline uint16_t le16_u(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static inline uint32_t le32_u(const uint8_t *p) { return (uint32_t)le16_u(p) | ((uint32_t)le16_u(p + 2) << 16); }

static void clean_to_poc(const void *addr, size_t len) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = (uintptr_t)4U << ((ctr >> 16) & 0xFU);
    if (line < 16U) line = 64U;
    uintptr_t p = (uintptr_t)addr & ~(line - 1U);
    uintptr_t end = (uintptr_t)addr + len;
    for (; p < end; p += line) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void sleep_ms(ULONG ms) {
    LARGE_INTEGER li;
    li.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &li);
}

typedef struct { int64_t x0; uint64_t x1; } SCM_RET;
static SCM_RET do_scm(uint32_t svc, uint32_t cmd, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    SCM_RET res = { -1, 0 };
    for (unsigned busy = 0; busy < 20U; busy++) {
        uint64_t fn = qcom_scm_fn(svc, cmd), sess = 0;
        for (unsigned r = 0; r < 100000U; r++) {
            register uint64_t x0 __asm__("x0") = fn;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a;
            register uint64_t x3 __asm__("x3") = b;
            register uint64_t x4 __asm__("x4") = c;
            register uint64_t x5 __asm__("x5") = 0;
            register uint64_t x6 __asm__("x6") = sess;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            res.x0 = (int64_t)x0; res.x1 = x1;
            if (res.x0 != QCOM_SCM_INTERRUPTED) break;
            fn = QCOM_SCM_INTERRUPTED;
            sess = x6;
        }
        if (res.x0 != QCOM_SCM_V2_EBUSY) break;
        sleep_ms(30);
    }
    return res;
}

static void ipcc_ring(SNS_ADSP_CTX *c, uint32_t client, uint32_t sig) {
    if (c->ipcc_va) wr32(c->ipcc_va, QCOM_IPCC_SEND, qcom_ipcc_id(client, sig));
}
static void kick_glink_cb(void *ctx) { ipcc_ring((SNS_ADSP_CTX *)ctx, QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP); }

static VOID SnsIpccDpc(PKDPC Dpc, PVOID Ctx, PVOID A1, PVOID A2) {
    (void)Dpc; (void)A1; (void)A2;
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)Ctx;
    KeSetEvent(&c->ipcc_evt, IO_NO_INCREMENT, FALSE);
}

static BOOLEAN SnsIpccIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ServiceContext;
    if (!c->ipcc_va) return FALSE;
    uint32_t bits = 0;
    BOOLEAN any = FALSE;
    for (unsigned n = 0; n < 32U; n++) {
        uint32_t id = rd32(c->ipcc_va, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr32(c->ipcc_va, QCOM_IPCC_RECV_CLEAR, id);
        any = TRUE;
        if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) bits |= EV_SMP2P;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= EV_GLINK;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= EV_AOP;
    }
    if (any) {
        __atomic_fetch_add(&c->ipcc_irq_cnt, 1U, __ATOMIC_RELAXED);
        if (bits) {
            __atomic_fetch_or(&c->ev_bits, (LONG)bits, __ATOMIC_RELEASE);
            KeInsertQueueDpc(&c->ipcc_dpc, NULL, NULL);
        }
    }
    return any;
}

static uint32_t wait_ipcc_events(SNS_ADSP_CTX *c, ULONG timeout_ms) {
    LONG b = __atomic_exchange_n(&c->ev_bits, 0, __ATOMIC_ACQ_REL);
    if (b) return (uint32_t)b;
    LARGE_INTEGER to;
    to.QuadPart = -(LONGLONG)timeout_ms * 10000LL;
    (void)KeWaitForSingleObject(&c->ipcc_evt, Executive, KernelMode, FALSE, timeout_ms ? &to : NULL);
    return (uint32_t)__atomic_exchange_n(&c->ev_bits, 0, __ATOMIC_ACQ_REL);
}

static BOOLEAN smem_lock(SNS_ADSP_CTX *c) {
    for (unsigned i = 0; i < 1000U; i++) {
        wr32(c->mutex_va, 0, 1U);
        if (rd32(c->mutex_va, 0) == 1U) return TRUE;
        KeStallExecutionProcessor(10);
    }
    return FALSE;
}
static void smem_unlock(SNS_ADSP_CTX *c) { wr32(c->mutex_va, 0, 0U); }

static int smem_alloc_item(SNS_ADSP_CTX *c, uint16_t id, uint32_t sz) {
    if (!smem_lock(c)) return -16;
    int rc = qcom_smem_alloc(&c->smem, &c->part, id, sz);
    smem_unlock(c);
    return (rc == QcomSmemExists) ? 0 : rc;
}
static volatile uint8_t *smem_get_item(SNS_ADSP_CTX *c, uint16_t id, uint32_t *sz_out) {
    uint32_t at = 0, sz = 0;
    if (qcom_smem_find(&c->smem, &c->part, id, &at, &sz) != QcomSmemOk) return NULL;
    if (sz_out) *sz_out = sz;
    return c->smem_va + at;
}

static BOOLEAN wait_reg_mask(volatile uint8_t *base, uint32_t off, uint32_t mask, uint32_t val, uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        if ((rd32(base, off) & mask) == val) return TRUE;
        sleep_ms(1);
    }
    return ((rd32(base, off) & mask) == val);
}

static BOOLEAN send_aoss_qmp_adsp_on(SNS_ADSP_CTX *c) {
    volatile uint8_t *q = c->aoss_va;
    if (!q || !c->ipcc_va) return FALSE;
    uint32_t magic = rd32(q, 0x00U), ver = rd32(q, 0x04U);
    uint32_t mlink = rd32(q, 0x24U), mlack = rd32(q, 0x28U);
    uint32_t mch   = rd32(q, 0x2CU), mcack = rd32(q, 0x30U);
    uint32_t msz   = rd32(q, 0x34U), off   = rd32(q, 0x38U);
    if (magic != 0x4D41494CU || ver != 1U || off < 0x3CU || off + 100U > 0x400U) return FALSE;
    BOOLEAN rdy = TRUE;
    if ((mlink & 0xFFFFU) != 0xFFFFU || (mlack & 0xFFFFU) != 0xFFFFU) {
        wr32(q, 0x10U, rd32(q, 0x0CU));
        wr32(q, 0x24U, 0x0000FFFFU);
        wr32(c->ipcc_va, QCOM_IPCC_SEND, 0U);
        rdy = wait_reg_mask(q, 0x28U, 0xFFFFU, 0xFFFFU, 500U);
    }
    if (rdy && ((mch & 0xFFFFU) != 0xFFFFU || (mcack & 0xFFFFU) != 0xFFFFU)) {
        wr32(q, 0x2CU, 0x0000FFFFU);
        wr32(c->ipcc_va, QCOM_IPCC_SEND, 0U);
        rdy = wait_reg_mask(q, 0x14U, 0xFFFFU, 0xFFFFU, 500U);
        if (rdy) {
            wr32(q, 0x18U, 0x0000FFFFU);
            wr32(c->ipcc_va, QCOM_IPCC_SEND, 0U);
            rdy = wait_reg_mask(q, 0x30U, 0xFFFFU, 0xFFFFU, 500U);
        }
    }
    if (!rdy || !wait_reg_mask(q, off, 0xFFFFFFFFU, 0U, 200U)) return FALSE;
    static const char msg[] = "{class: image, res: load_state, name: adsp, val: on}";
    uint8_t buf[96];
    for (size_t i = 0; i < sizeof(buf); i++) buf[i] = 0;
    uint32_t len = 0;
    while (msg[len] && len < 92U) { buf[len] = (uint8_t)msg[len]; len++; }
    uint32_t txLen = (len + 4U) & ~3U;
    if (txLen < 64U) txLen = 64U;
    if (msz >= 4U && txLen + 4U > msz) txLen = (msz - 4U) & ~3U;
    for (uint32_t i = 0; i < txLen; i += 4U) {
        wr32(q, off + 4U + i, le32_u(buf + i));
    }
    wr32(q, off, txLen);
    (void)rd32(q, off);
    wr32(c->ipcc_va, QCOM_IPCC_SEND, 0U);
    BOOLEAN ok = wait_reg_mask(q, off, 0xFFFFFFFFU, 0U, 1000U);
    if (!ok) wr32(q, off, 0U);
    return ok;
}

static void rpmh_send_one(SNS_ADSP_CTX *c, uint32_t addr, uint32_t val) {
    if (!c->rsc_va || !addr) return;
    volatile uint8_t *tcs = c->rsc_va + 0x0D00U;
    if (!wait_reg_mask(tcs, 0x28U, 1U, 1U, 10U)) return;
    uint32_t svIrq = rd32(tcs, 0x00U), svEn = rd32(tcs, 0x2CU);
    uint32_t svM = rd32(tcs, 0x34U), svA = rd32(tcs, 0x38U), svD = rd32(tcs, 0x3CU);
    wr32(tcs, 0x08U, 1U);
    if ((svIrq & 1U) == 0U) wr32(tcs, 0x00U, svIrq | 1U);
    wr32(tcs, 0x2CU, 0U);
    wr32(tcs, 0x34U, 8U | 0x100U | 0x10000U);
    wr32(tcs, 0x38U, addr);
    wr32(tcs, 0x3CU, val);
    wr32(tcs, 0x2CU, 1U);
    uint32_t ctrl = rd32(tcs, 0x24U);
    ctrl &= ~(1U << 24); wr32(tcs, 0x24U, ctrl); (void)rd32(tcs, 0x24U);
    ctrl &= ~(1U << 16); wr32(tcs, 0x24U, ctrl); (void)rd32(tcs, 0x24U);
    ctrl |=  (1U << 16); wr32(tcs, 0x24U, ctrl); (void)rd32(tcs, 0x24U);
    ctrl |=  (1U << 24); wr32(tcs, 0x24U, ctrl);
    (void)wait_reg_mask(tcs, 0x04U, 1U, 1U, 100U);
    BOOLEAN id = wait_reg_mask(tcs, 0x28U, 1U, 1U, 10U);
    if (id) {
        wr32(tcs, 0x2CU, 0U); wr32(tcs, 0x34U, svM); wr32(tcs, 0x38U, svA); wr32(tcs, 0x3CU, svD);
        wr32(tcs, 0x2CU, svEn);
    }
    wr32(tcs, 0x08U, 1U);
    if (svIrq != rd32(tcs, 0x00U)) wr32(tcs, 0x00U, svIrq);
}

static void rpmh_vote_adsp(SNS_ADSP_CTX *c, BOOLEAN on) {
    if (!c->rsc_va) return;
    if (on) {
        uint32_t idx = 0;
        if (c->has_xo) {
            (void)qcom_rpmh_level_index(&c->xo_res, 0x080U, &idx);
            rpmh_send_one(c, c->xo_res.address, idx);
        }
        if (c->has_rails) {
            (void)qcom_rpmh_level_index(&c->lcx_res, 0x180U, &idx);
            rpmh_send_one(c, c->lcx_res.address, idx);
            (void)qcom_rpmh_level_index(&c->lmx_res, 0x180U, &idx);
            rpmh_send_one(c, c->lmx_res.address, idx);
        }
        if (c->has_ldob1) {
            rpmh_send_one(c, c->ldob1_res.address + 0x0U, 1800U);
            rpmh_send_one(c, c->ldob1_res.address + 0x8U, 7U);
            rpmh_send_one(c, c->ldob1_res.address + 0x4U, 1U);
        }
    } else if (c->has_rails) {
        rpmh_send_one(c, c->lcx_res.address, 0U);
        rpmh_send_one(c, c->lmx_res.address, 0U);
    }
}

static BOOLEAN read_whole_file(const WCHAR *path, uint8_t *buf, ULONG cap, ULONG *out_len) {
    UNICODE_STRING u; OBJECT_ATTRIBUTES oa; IO_STATUS_BLOCK isb; HANDLE fh = NULL;
    RtlInitUnicodeString(&u, path);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS st = ZwCreateFile(&fh, GENERIC_READ, &oa, &isb, NULL, 0,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, 1U /* FILE_OPEN */,
                               0x00000020U /* FILE_SYNCHRONOUS_IO_NONALERT */, NULL, 0);
    if (!NT_SUCCESS(st)) return FALSE;
    LARGE_INTEGER off; off.QuadPart = 0;
    ULONG total = 0;
    while (total < cap) {
        ULONG chunk = (cap - total > 262144U) ? 262144U : (cap - total);
        st = ZwReadFile(fh, NULL, NULL, NULL, &isb, buf + total, chunk, &off, NULL);
        if (!NT_SUCCESS(st) || isb.Information == 0U) break;
        total += (ULONG)isb.Information;
        off.QuadPart = (LONGLONG)total;
    }
    ZwClose(fh);
    if (out_len) *out_len = total;
    return total > 0U;
}

static const WCHAR *const g_AdspFwDirs[] = {
    L"\\??\\C:\\Windows\\System32\\drivers\\sheng_adsp\\",
    L"\\??\\C:\\Windows\\System32\\drivers\\WinShengFw\\fw_adsp\\",
    L"\\??\\C:\\Windows\\System32\\drivers\\s23audio\\fw\\"
};

static void build_fw_path_in(WCHAR *dst, const WCHAR *dir, const WCHAR *base, const WCHAR *ext, int seg_idx) {
    size_t p = 0;
    for (size_t i = 0; dir[i]; i++) dst[p++] = dir[i];
    for (size_t i = 0; base[i]; i++) dst[p++] = base[i];
    dst[p++] = L'.';
    if (seg_idx < 0) {
        for (size_t i = 0; ext[i]; i++) dst[p++] = ext[i];
    } else {
        dst[p++] = L'b';
        dst[p++] = (WCHAR)(L'0' + (seg_idx / 10));
        dst[p++] = (WCHAR)(L'0' + (seg_idx % 10));
    }
    dst[p] = 0;
}

static const WCHAR *g_ResolvedAdspDir = NULL;

static void build_fw_path(WCHAR *dst, const WCHAR *base, const WCHAR *ext, int seg_idx) {
    const WCHAR *dir = g_ResolvedAdspDir ? g_ResolvedAdspDir : g_AdspFwDirs[0];
    build_fw_path_in(dst, dir, base, ext, seg_idx);
}

static void copy_to_io64(volatile uint8_t *dst, const uint8_t *src, size_t n) {
    size_t i = 0;
    while (i < n && (((uintptr_t)(dst + i) & 7U) != 0U)) { dst[i] = src[i]; i++; }
    while (i + 8U <= n) {
        uint64_t v = 0;
        memcpy(&v, src + i, 8U);
        *(volatile uint64_t *)(dst + i) = v;
        i += 8U;
    }
    while (i < n) { dst[i] = src[i]; i++; }
}
static void zero_io64(volatile uint8_t *dst, size_t n) {
    size_t i = 0;
    while (i < n && (((uintptr_t)(dst + i) & 7U) != 0U)) { dst[i] = 0U; i++; }
    while (i + 8U <= n) { *(volatile uint64_t *)(dst + i) = 0ULL; i += 8U; }
    while (i < n) { dst[i] = 0U; i++; }
}

static BOOLEAN pil_boot_split_elf(const WCHAR *imgName, uint32_t pasId, uint64_t carvePa, uint32_t carveSz,
                                  PVOID *outMetaVa, SIZE_T *outMetaSz,
                                  uint32_t *fail_stage, int64_t *scm_x0, uint64_t *scm_x1) {
    if (outMetaVa) *outMetaVa = NULL;
    if (outMetaSz) *outMetaSz = 0;
    if (fail_stage) *fail_stage = 0;
    if (scm_x0) *scm_x0 = 0;
    if (scm_x1) *scm_x1 = 0;
    WCHAR path[160];
    uint8_t *mdt = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 65536U, SNS_POOL_TAG);
    if (!mdt) { if (fail_stage) *fail_stage = 1; return FALSE; }
    ULONG mdtLen = 0;
    BOOLEAN found = FALSE;
    for (size_t d = 0; d < sizeof(g_AdspFwDirs) / sizeof(g_AdspFwDirs[0]); d++) {
        build_fw_path_in(path, g_AdspFwDirs[d], imgName, L"mdt", -1);
        if (read_whole_file(path, mdt, 65536U, &mdtLen) && mdtLen >= 52U &&
            mdt[0] == 0x7FU && mdt[1] == 'E' && mdt[2] == 'L' && mdt[3] == 'F') {
            g_ResolvedAdspDir = g_AdspFwDirs[d];
            found = TRUE;
            break;
        }
    }
    if (!found) {
        if (fail_stage) *fail_stage = 2;
        if (scm_x1) *scm_x1 = mdtLen;
        ExFreePoolWithTag(mdt, SNS_POOL_TAG);
        return FALSE;
    }

    uint32_t phoff = le32_u(mdt + 28U), phnum = le16_u(mdt + 44U);
    if (phoff + phnum * 32U > mdtLen) { if (fail_stage) *fail_stage = 3; ExFreePoolWithTag(mdt, SNS_POOL_TAG); return FALSE; }

    uint64_t minPa = 0xFFFFFFFFFFFFFFFFULL, maxPa = 0ULL;
    BOOLEAN reloc = FALSE;
    for (uint32_t i = 0; i < phnum; i++) {
        const uint8_t *ph = mdt + phoff + i * 32U;
        uint32_t pt = le32_u(ph + 0), fl = le32_u(ph + 24), pa = le32_u(ph + 12), ms = le32_u(ph + 20);
        if (pt != 1U || ((fl >> 24) & 7U) == 2U || ms == 0U) continue;
        if (fl & (1U << 27)) reloc = TRUE;
        if ((uint64_t)pa < minPa) minPa = (uint64_t)pa;
        uint64_t e = ((uint64_t)pa + (uint64_t)ms + 0xFFFULL) & ~0xFFFULL;
        if (e > maxPa) maxPa = e;
    }
    if (minPa >= maxPa || (maxPa - minPa) > (uint64_t)carveSz) {
        if (fail_stage) *fail_stage = 4;
        ExFreePoolWithTag(mdt, SNS_POOL_TAG);
        return FALSE;
    }

    SIZE_T metaSz = ((SIZE_T)mdtLen + 0xFFFU) & ~(SIZE_T)0xFFFU;
    PHYSICAL_ADDRESS lo, hi, bd;
    lo.QuadPart = 0; hi.QuadPart = 0xFFFFFFFFULL; bd.QuadPart = 0;
    PVOID metaVa = MmAllocateContiguousMemorySpecifyCache(metaSz, lo, hi, bd, MmNonCached);
    if (!metaVa) { if (fail_stage) *fail_stage = 5; ExFreePoolWithTag(mdt, SNS_POOL_TAG); return FALSE; }
    memset(metaVa, 0, metaSz);
    for (ULONG i = 0; i < mdtLen; i++) ((uint8_t *)metaVa)[i] = mdt[i];
    __asm__ volatile("dsb sy" ::: "memory");
    uint64_t metaPa = (uint64_t)MmGetPhysicalAddress(metaVa).QuadPart;

    SCM_RET r = do_scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE,
                       qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pasId, metaPa, 0);
    if (r.x0 != 0 || r.x1 != 0) {
        if (fail_stage) *fail_stage = 6;
        if (scm_x0) *scm_x0 = r.x0;
        if (scm_x1) *scm_x1 = r.x1;
        MmFreeContiguousMemorySpecifyCache(metaVa, metaSz, MmNonCached);
        ExFreePoolWithTag(mdt, SNS_POOL_TAG);
        return FALSE;
    }
    if (reloc) {
        r = do_scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_MEM_SETUP,
                   qcom_scm_args(3, 0, 0, 0), pasId, carvePa, maxPa - minPa);
        if (r.x0 != 0 || r.x1 != 0) {
            if (fail_stage) *fail_stage = 7;
            if (scm_x0) *scm_x0 = r.x0;
            if (scm_x1) *scm_x1 = r.x1;
            MmFreeContiguousMemorySpecifyCache(metaVa, metaSz, MmNonCached);
            ExFreePoolWithTag(mdt, SNS_POOL_TAG);
            return FALSE;
        }
    }

    uint8_t *bounce = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 65536U, SNS_POOL_TAG);
    BOOLEAN segOk = (bounce != NULL);
    uint64_t baseOffset = reloc ? minPa : carvePa;
    for (uint32_t i = 0; segOk && i < phnum; i++) {
        const uint8_t *ph = mdt + phoff + i * 32U;
        uint32_t pt = le32_u(ph + 0), fl = le32_u(ph + 24), pa = le32_u(ph + 12);
        uint32_t fs = le32_u(ph + 16), ms = le32_u(ph + 20);
        if (pt != 1U || ((fl >> 24) & 7U) == 2U || ms == 0U) continue;
        uint64_t dstPhys = carvePa + ((uint64_t)pa - baseOffset);
        uint64_t mapPhys = dstPhys & ~0xFFFULL;
        uint32_t lead    = (uint32_t)(dstPhys - mapPhys);
        SIZE_T mapSz     = ((SIZE_T)lead + (SIZE_T)ms + 0xFFFU) & ~(SIZE_T)0xFFFU;
        PHYSICAL_ADDRESS cpa; cpa.QuadPart = (LONGLONG)mapPhys;
        volatile uint8_t *dst = (volatile uint8_t *)MmMapIoSpace(cpa, mapSz, MmWriteCombined);
        if (!dst) { segOk = FALSE; break; }
        if (fs > 0U) {
            build_fw_path(path, imgName, NULL, (int)i);
            UNICODE_STRING u; OBJECT_ATTRIBUTES oa; IO_STATUS_BLOCK isb; HANDLE fh = NULL;
            RtlInitUnicodeString(&u, path);
            InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
            if (!NT_SUCCESS(ZwCreateFile(&fh, GENERIC_READ, &oa, &isb, NULL, 0,
                                         FILE_SHARE_READ | FILE_SHARE_WRITE, 1U, 0x20U, NULL, 0))) {
                if (scm_x1) *scm_x1 = i;
                MmUnmapIoSpace((PVOID)dst, mapSz);
                segOk = FALSE; break;
            }
            LARGE_INTEGER off; off.QuadPart = 0;
            uint32_t done = 0;
            while (done < fs) {
                ULONG n = (fs - done > 65536U) ? 65536U : (fs - done);
                NTSTATUS st = ZwReadFile(fh, NULL, NULL, NULL, &isb, bounce, n, &off, NULL);
                if (!NT_SUCCESS(st) || isb.Information == 0U) { if (scm_x1) *scm_x1 = (0x100U | i); segOk = FALSE; break; }
                ULONG got = (ULONG)isb.Information;
                copy_to_io64(dst + lead + done, bounce, got);
                done += got;
                off.QuadPart = (LONGLONG)done;
            }
            ZwClose(fh);
            if (done != fs) segOk = FALSE;
        }
        if (segOk && ms > fs) {
            zero_io64(dst + lead + fs, (size_t)(ms - fs));
        }
        __asm__ volatile("dsb sy" ::: "memory");
        MmUnmapIoSpace((PVOID)dst, mapSz);
    }
    if (bounce) ExFreePoolWithTag(bounce, SNS_POOL_TAG);

    BOOLEAN ok = FALSE;
    if (!segOk) {
        if (fail_stage) *fail_stage = 8;
    } else {
        r = do_scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET,
                   qcom_scm_args(1, 0, 0, 0), pasId, 0, 0);
        ok = (r.x0 == 0 && r.x1 == 0);
        if (!ok) {
            if (fail_stage) *fail_stage = 9;
            if (scm_x0) *scm_x0 = r.x0;
            if (scm_x1) *scm_x1 = r.x1;
        }
    }
    ExFreePoolWithTag(mdt, SNS_POOL_TAG);
    if (ok && outMetaVa && outMetaSz) {
        *outMetaVa = metaVa;
        *outMetaSz = metaSz;
    } else {
        MmFreeContiguousMemorySpecifyCache(metaVa, metaSz, MmNonCached);
    }
    return ok;
}

static int adsp_qrtr_send_cb(void *ctx, const uint8_t *pkt, uint32_t len) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    if (c->tx_count >= 64U || len > 1200U) return -1;
    uint32_t slot = (c->tx_head + c->tx_count) % 64U;
    for (uint32_t i = 0; i < len; i++) c->tx_q[slot][i] = pkt[i];
    c->tx_len[slot] = len;
    c->tx_count++;
    return 0;
}

static int tftp_try_open_read(const WCHAR *fullPath, uint8_t **out_buf, uint32_t *out_len) {
    UNICODE_STRING u;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK isb;
    HANDLE fh = NULL;
    RtlInitUnicodeString(&u, fullPath);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwCreateFile(&fh, GENERIC_READ, &oa, &isb, NULL, 0,
                                 FILE_SHARE_READ | FILE_SHARE_WRITE, 1U /* FILE_OPEN */,
                                 0x20U /* FILE_SYNCHRONOUS_IO_NONALERT */, NULL, 0))) {
        return -1;
    }
    FILE_STANDARD_INFORMATION fsi;
    for (size_t i = 0; i < sizeof(fsi); i++) ((uint8_t *)&fsi)[i] = 0;
    if (!NT_SUCCESS(ZwQueryInformationFile(fh, &isb, &fsi, sizeof(fsi), FileStandardInformation)) ||
        fsi.EndOfFile.QuadPart < 0 || fsi.EndOfFile.QuadPart > (LONGLONG)QCOM_TFTP_MAX_FILE_SZ) {
        ZwClose(fh);
        return -1;
    }
    uint32_t sz = (uint32_t)fsi.EndOfFile.QuadPart;
    uint8_t *buf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sz ? sz : 1U, SNS_POOL_TAG);
    if (!buf) {
        ZwClose(fh);
        return -1;
    }
    uint32_t done = 0;
    LARGE_INTEGER off; off.QuadPart = 0;
    while (done < sz) {
        ULONG chunk = sz - done;
        NTSTATUS st = ZwReadFile(fh, NULL, NULL, NULL, &isb, buf + done, chunk, &off, NULL);
        if (!NT_SUCCESS(st) || isb.Information == 0U) break;
        done += (ULONG)isb.Information;
        off.QuadPart = (LONGLONG)done;
    }
    ZwClose(fh);
    if (done != sz) {
        ExFreePoolWithTag(buf, SNS_POOL_TAG);
        return -1;
    }
    *out_buf = buf;
    *out_len = sz;
    return 0;
}

static int tftp_starts_with_ci(const char *s, const char *pfx) {
    while (*pfx) {
        char a = (*s >= 'A' && *s <= 'Z') ? (char)(*s + 32) : *s;
        char b = (*pfx >= 'A' && *pfx <= 'Z') ? (char)(*pfx + 32) : *pfx;
        if (a != b) return 0;
        s++; pfx++;
    }
    return 1;
}

static void tftp_build_wpath(WCHAR *dst, size_t cap, const WCHAR *root, const WCHAR *sub, const char *rel) {
    size_t n = 0;
    for (size_t i = 0; root[i] && n + 2 < cap; i++) dst[n++] = root[i];
    if (sub && sub[0]) {
        for (size_t i = 0; sub[i] && n + 2 < cap; i++) dst[n++] = sub[i];
        if (rel && rel[0] && n + 2 < cap && dst[n - 1U] != L'\\') dst[n++] = L'\\';
    }
    size_t base_n = n;
    if (rel) {
        size_t i = 0;
        while (rel[i] && n + 2 < cap) {
            while (rel[i] == '/' || rel[i] == '\\') i++;
            if (!rel[i]) break;
            size_t start = i;
            while (rel[i] && rel[i] != '/' && rel[i] != '\\') i++;
            size_t slen = i - start;
            if (slen == 1U && rel[start] == '.') continue;
            if (slen == 2U && rel[start] == '.' && rel[start + 1U] == '.') {
                if (n > base_n) {
                    if (dst[n - 1U] == L'\\') n--;
                    while (n > base_n && dst[n - 1U] != L'\\') n--;
                }
                continue;
            }
            if (n > 0 && dst[n - 1U] != L'\\' && n + 2 < cap) dst[n++] = L'\\';
            for (size_t k = 0; k < slen && n + 2 < cap; k++) {
                dst[n++] = (WCHAR)(uint8_t)rel[start + k];
            }
        }
    }
    while (n > 7U && dst[n - 1U] == L'\\') n--;
    dst[n] = 0;
}

static const char *const g_FsStrip[] = {
    "", "readonly/vendor/firmware/", "readonly/firmware/", "readonly/",
    "readwrite/", "mnt/vendor/persist/", "persist/", "vendor/etc/",
    "vendor/dsp/adsp/", "vendor/lib/rfsa/adsp/", "dsp/adsp/", "lib/rfsa/adsp/",
    "usr/share/qcom/sm8550/Xiaomi/sheng/", "sm8550/Xiaomi/sheng/"
};
static const WCHAR *const g_FsRoots[] = {
    L"\\??\\C:\\Windows\\System32\\drivers\\sheng_persist\\",
    L"\\??\\C:\\Windows\\System32\\drivers\\sheng_adsp\\",
    L"\\??\\C:\\Windows\\System32\\drivers\\s23audio\\fw\\"
};
static const WCHAR *const g_FsSubs[] = {
    L"", L"sensors", L"sensors\\config", L"sensors\\registry", L"sensors\\registry\\registry", L"rfs", L"hlos_rfs"
};

static int adsp_tftp_read_cb(void *ctx, const char *req_path, uint8_t **out_buf, uint32_t *out_len) {
    (void)ctx;
    if (!req_path || !req_path[0]) return -1;
    while (*req_path == '/' || *req_path == '\\') req_path++;
    WCHAR wpath[320];

    for (size_t r = 0; r < sizeof(g_FsRoots) / sizeof(g_FsRoots[0]); r++) {
        for (size_t p = 0; p < sizeof(g_FsStrip) / sizeof(g_FsStrip[0]); p++) {
            const char *rel = req_path;
            if (g_FsStrip[p][0]) {
                if (!tftp_starts_with_ci(req_path, g_FsStrip[p])) continue;
                size_t plen = 0; while (g_FsStrip[p][plen]) plen++;
                rel = req_path + plen;
                while (*rel == '/' || *rel == '\\') rel++;
            }
            if (!rel[0]) continue;
            for (size_t s = 0; s < sizeof(g_FsSubs) / sizeof(g_FsSubs[0]); s++) {
                tftp_build_wpath(wpath, 320, g_FsRoots[r], g_FsSubs[s], rel);
                if (tftp_try_open_read(wpath, out_buf, out_len) == 0) return 0;
            }
        }
    }
    return -1;
}

static int fs_try_stat(const WCHAR *fullPath, int *out_is_dir, uint64_t *out_size) {
    UNICODE_STRING u;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK isb;
    HANDLE fh = NULL;
    RtlInitUnicodeString(&u, fullPath);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    /* FILE_READ_ATTRIBUTES | SYNCHRONIZE (0x00100080) opens BOTH files AND directories! */
    if (!NT_SUCCESS(ZwCreateFile(&fh, 0x00100080U, &oa, &isb, NULL, 0,
                                 7U /* R|W|D */, 1U /* FILE_OPEN */,
                                 0x20U /* FILE_SYNCHRONOUS_IO_NONALERT */, NULL, 0))) {
        return -1;
    }
    FILE_STANDARD_INFORMATION fsi;
    for (size_t i = 0; i < sizeof(fsi); i++) ((uint8_t *)&fsi)[i] = 0;
    NTSTATUS st = ZwQueryInformationFile(fh, &isb, &fsi, sizeof(fsi), FileStandardInformation);
    ZwClose(fh);
    if (!NT_SUCCESS(st)) return -1;
    if (out_is_dir) *out_is_dir = fsi.Directory ? 1 : 0;
    if (out_size)   *out_size   = fsi.Directory ? 0ULL : (uint64_t)fsi.EndOfFile.QuadPart;
    return 0;
}

static int adsp_fs_stat_cb(void *ctx, const char *req_path, int *out_is_dir, uint64_t *out_size) {
    (void)ctx;
    if (!req_path || !req_path[0]) return -1;
    while (*req_path == '/' || *req_path == '\\') req_path++;
    WCHAR wpath[320];

    for (size_t r = 0; r < sizeof(g_FsRoots) / sizeof(g_FsRoots[0]); r++) {
        for (size_t p = 0; p < sizeof(g_FsStrip) / sizeof(g_FsStrip[0]); p++) {
            const char *rel = req_path;
            if (g_FsStrip[p][0]) {
                if (!tftp_starts_with_ci(req_path, g_FsStrip[p])) continue;
                size_t plen = 0; while (g_FsStrip[p][plen]) plen++;
                rel = req_path + plen;
                while (*rel == '/' || *rel == '\\') rel++;
            }
            for (size_t s = 0; s < sizeof(g_FsSubs) / sizeof(g_FsSubs[0]); s++) {
                if (!rel[0] && !g_FsSubs[s][0]) continue;
                tftp_build_wpath(wpath, 320, g_FsRoots[r], g_FsSubs[s], rel);
                if (fs_try_stat(wpath, out_is_dir, out_size) == 0) return 0;
            }
        }
    }
    return -1;
}

static int fs_try_list_dir(const WCHAR *fullPath, uint8_t **out_names, uint32_t *out_len) {
    UNICODE_STRING u;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK isb;
    HANDLE fh = NULL;
    RtlInitUnicodeString(&u, fullPath);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    /* FILE_LIST_DIRECTORY | SYNCHRONIZE (0x00100001), FILE_DIRECTORY_FILE | SYNCHRONOUS (0x21) */
    if (!NT_SUCCESS(ZwCreateFile(&fh, 0x00100001U, &oa, &isb, NULL, 0,
                                 7U, 1U, 0x21U, NULL, 0))) {
        return -1;
    }
    const uint32_t qsz = 4096U;
    const uint32_t cap = 32768U;
    uint8_t *qbuf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, qsz, SNS_POOL_TAG);
    uint8_t *nbuf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, cap, SNS_POOL_TAG);
    if (!qbuf || !nbuf) {
        if (qbuf) ExFreePoolWithTag(qbuf, SNS_POOL_TAG);
        if (nbuf) ExFreePoolWithTag(nbuf, SNS_POOL_TAG);
        ZwClose(fh);
        return -1;
    }
    uint32_t npos = 0;
    BOOLEAN restart = TRUE;
    for (unsigned iter = 0; iter < 64U; iter++) {
        NTSTATUS st = ZwQueryDirectoryFile(fh, NULL, NULL, NULL, &isb, qbuf, qsz,
                                           FileDirectoryInformation, FALSE, NULL, restart);
        restart = FALSE;
        if (!NT_SUCCESS(st) || isb.Information == 0U) break;
        uint32_t off = 0;
        for (;;) {
            PFILE_DIRECTORY_INFORMATION e = (PFILE_DIRECTORY_INFORMATION)(qbuf + off);
            uint32_t chars = e->FileNameLength / 2U;
            int is_dot = (chars == 1U && e->FileName[0] == L'.') ||
                         (chars == 2U && e->FileName[0] == L'.' && e->FileName[1] == L'.');
            if (!is_dot && chars > 0U && npos + chars + 1U <= cap) {
                for (uint32_t k = 0; k < chars; k++) {
                    WCHAR wc = e->FileName[k];
                    nbuf[npos++] = (wc < 128U) ? (uint8_t)wc : (uint8_t)'_';
                }
                nbuf[npos++] = 0;
            }
            if (e->NextEntryOffset == 0U || off + e->NextEntryOffset >= qsz) break;
            off += e->NextEntryOffset;
        }
    }
    ExFreePoolWithTag(qbuf, SNS_POOL_TAG);
    ZwClose(fh);
    *out_names = nbuf;
    *out_len   = npos;
    return 0;
}

static int adsp_fs_list_dir_cb(void *ctx, const char *req_path, uint8_t **out_names, uint32_t *out_len) {
    (void)ctx;
    if (!req_path || !req_path[0]) return -1;
    while (*req_path == '/' || *req_path == '\\') req_path++;
    WCHAR wpath[320];

    for (size_t r = 0; r < sizeof(g_FsRoots) / sizeof(g_FsRoots[0]); r++) {
        for (size_t p = 0; p < sizeof(g_FsStrip) / sizeof(g_FsStrip[0]); p++) {
            const char *rel = req_path;
            if (g_FsStrip[p][0]) {
                if (!tftp_starts_with_ci(req_path, g_FsStrip[p])) continue;
                size_t plen = 0; while (g_FsStrip[p][plen]) plen++;
                rel = req_path + plen;
                while (*rel == '/' || *rel == '\\') rel++;
            }
            for (size_t s = 0; s < sizeof(g_FsSubs) / sizeof(g_FsSubs[0]); s++) {
                if (!rel[0] && !g_FsSubs[s][0]) continue;
                tftp_build_wpath(wpath, 320, g_FsRoots[r], g_FsSubs[s], rel);
                if (fs_try_list_dir(wpath, out_names, out_len) == 0) return 0;
            }
        }
    }
    return -1;
}

static void adsp_tftp_free_cb(void *ctx, uint8_t *buf) {
    (void)ctx;
    if (buf) ExFreePoolWithTag(buf, SNS_POOL_TAG);
}

static void adsp_tftp_log_cb(void *ctx, const char *op, const char *path, uint32_t a, uint32_t b) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    if (c->tftp_logs < 48U) {
        c->tftp_logs++;
        WINSHENG_KLOG *lg = SnsGetLog();
        klog_str(lg, "ADSP_TFTP: "); klog_str(lg, op);
        klog_str(lg, " '"); klog_str(lg, path ? path : "");
        klog_str(lg, "' a="); klog_u32(lg, a);
        klog_str(lg, " b="); klog_u32(lg, b);
        klog_nl(lg);
        SnsFlushLog();
    }
}

static void adsp_tftp_qrtr_rx(void *ctx, QcomQrtr *q, uint32_t port,
                              uint32_t node, uint32_t from_port,
                              const uint8_t *data, uint32_t length) {
    (void)q;
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    qcom_tftp_on_packet(&c->tftp, port, node, from_port, data, length);
}

static void adsp_als_lux_cb(void *ctx, uint32_t lux, uint32_t acc) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    if (c->lux_logs < 12U) {
        c->lux_logs++;
        WINSHENG_KLOG *lg = SnsGetLog();
        klog_str(lg, "ADSP_ALS_LIVE: lux="); klog_u32(lg, lux);
        klog_str(lg, " acc="); klog_u32(lg, acc);
        klog_str(lg, " irqs="); klog_u32(lg, c->ipcc_irq_cnt);
        klog_nl(lg);
        SnsFlushLog();
    }
    SnsNotifyLiveAlsLux(c->owner_ext, lux, acc);
}

static void adsp_als_log_cb(void *ctx, const char *ev, uint32_t a, uint32_t b) {
    (void)ctx;
    WINSHENG_KLOG *lg = SnsGetLog();
    klog_str(lg, "ADSP_QRTR: "); klog_str(lg, ev);
    klog_str(lg, " a="); klog_hex32(lg, a);
    klog_str(lg, " b="); klog_hex32(lg, b);
    klog_nl(lg);
    SnsFlushLog();
}

static void adsp_als_str_cb(void *ctx, const char *ev, const char *s, uint32_t a) {
    (void)ctx;
    WINSHENG_KLOG *lg = SnsGetLog();
    klog_str(lg, "ADSP_QRTR: "); klog_str(lg, ev);
    klog_str(lg, " msg="); klog_hex32(lg, a);
    klog_str(lg, " name="); klog_str(lg, s);
    klog_nl(lg);
    SnsFlushLog();
}

static void glink_state_cb(void *ctx, QcomGlinkChannel *ch, int up) {
    (void)ch;
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    WINSHENG_KLOG *lg = SnsGetLog();
    klog_str(lg, "ADSP_GLINK: IPCRTR up="); klog_u32(lg, up ? 1U : 0U); klog_nl(lg);
    SnsFlushLog();
    if (up) sns_als_engine_link_up(&c->als_eng);
}

static void glink_rx_cb(void *ctx, QcomGlinkChannel *ch, const uint8_t *data, uint32_t len) {
    (void)ch;
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    sns_als_engine_rx_packet(&c->als_eng, data, len);
}

#define FASTRPC_HEAP_BYTES   (4U * 1024U * 1024U)

static void adsp_flis_log_cb(void *ctx, const char *op, const char *s, uint32_t a, uint32_t b) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    if (c->flis_logs < 28U) {
        c->flis_logs++;
        WINSHENG_KLOG *lg = SnsGetLog();
        klog_str(lg, "ADSP_FLIS: "); klog_str(lg, op);
        klog_str(lg, " '"); klog_str(lg, s ? s : "");
        klog_str(lg, "' a="); klog_hex32(lg, a);
        klog_str(lg, " b="); klog_hex32(lg, b);
        klog_nl(lg);
        SnsFlushLog();
    }
}

static void fastrpc_queue_stage(SNS_ADSP_CTX *c, uint8_t stage) {
    if (!c->fastrpc_dma_va || !c->fastrpc_dma_pa) return;
    int rc = -1;
    if (stage == 1U) {
        rc = qcom_fastrpc_build_attach_pd(c->fastrpc_dma_va, c->fastrpc_dma_pa, 1U, 100, QCOM_FASTRPC_PD_ROOT, &c->fastrpc_msg);
    } else if (stage == 4U) {
        rc = qcom_fastrpc_build_attach_sns(c->fastrpc_dma_va, c->fastrpc_dma_pa, 4U, 103, &c->fastrpc_msg);
    } else if (stage == 6U) {
        c->fastrpc_h_lis = 3U;
        rc = qcom_fastrpc_build_invoke0(c->fastrpc_dma_va, c->fastrpc_dma_pa, 6U, 103, QCOM_FASTRPC_PD_SENSORS,
                                        3U, 3U /* adsp_listener_init2 */, &c->fastrpc_msg);
    } else if (stage == 7U) {
        rc = qcom_fastrpc_build_remotectl_open(c->fastrpc_dma_va, c->fastrpc_dma_pa, 7U, 103, QCOM_FASTRPC_PD_SENSORS,
                                               "adsp_default_listener", &c->fastrpc_out0_off, &c->fastrpc_msg);
    } else if (stage == 8U) {
        rc = qcom_fastrpc_build_invoke0(c->fastrpc_dma_va, c->fastrpc_dma_pa, 8U, 103, QCOM_FASTRPC_PD_SENSORS,
                                        c->fastrpc_h_def, 0U /* adsp_default_listener_register */, &c->fastrpc_msg);
    } else if (stage == 9U && c->fastrpc_heap_va && c->fastrpc_heap_pa) {
        rc = qcom_flis_build_next2(&c->flis, c->fastrpc_heap_va, c->fastrpc_heap_pa,
                                   103, QCOM_FASTRPC_PD_SENSORS, 0U, 0, 0U, &c->fastrpc_msg);
        if (rc == 0) {
            clean_to_poc(c->fastrpc_heap_va + FLIS_META_OFF, QCOM_FASTRPC_PAGE_SIZE);
            c->fastrpc_stage = stage;
            c->fastrpc_tx_pending = 1U;
        }
        return;
    }
    if (rc == 0) {
        clean_to_poc(c->fastrpc_dma_va, QCOM_FASTRPC_PAGE_SIZE);
        c->fastrpc_stage = stage;
        c->fastrpc_tx_pending = 1U;
    }
}

static void fastrpc_state_cb(void *ctx, QcomGlinkChannel *ch, int up) {
    (void)ch;
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    WINSHENG_KLOG *lg = SnsGetLog();
    klog_str(lg, "ADSP_FASTRPC: ch up="); klog_u32(lg, up ? 1U : 0U); klog_nl(lg);
    SnsFlushLog();
    if (!up) {
        qcom_flis_shutdown(&c->flis);
        c->fastrpc_stage = 0U;
        c->fastrpc_tx_pending = 0U;
    } else if (c->fastrpc_stage == 0U) {
        fastrpc_queue_stage(c, 1U);
    }
}

static void fastrpc_rx_cb(void *ctx, QcomGlinkChannel *ch, const uint8_t *data, uint32_t len) {
    (void)ch;
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ctx;
    uint64_t rctx = 0;
    int32_t rv = -1;
    if (qcom_fastrpc_parse_rsp(data, len, &rctx, &rv) != 0) return;

    uint8_t st = c->fastrpc_stage;
    if (st == 9U && c->fastrpc_heap_va && c->fastrpc_heap_pa) {
        if (rv != 0) {
            WINSHENG_KLOG *lg = SnsGetLog();
            klog_str(lg, "ADSP_FASTRPC_RSP: next2 err rv="); klog_hex32(lg, (uint32_t)rv); klog_nl(lg);
            SnsFlushLog();
            c->fastrpc_stage = 10U;
            return;
        }
        clean_to_poc(c->fastrpc_heap_va + FLIS_META_OFF, QCOM_FASTRPC_PAGE_SIZE);
        const uint32_t *out0 = (const uint32_t *)(c->fastrpc_heap_va + FLIS_META_OFF + c->flis.out0_off);
        uint32_t lctx = out0[0], lhandle = out0[1], lsc = out0[2], lreq = out0[3];
        if (lreq > 0U && lreq <= FLIS_IN_CAP) {
            clean_to_poc(c->fastrpc_heap_va + FLIS_IN_OFF, lreq);
        }
        uint32_t prev_len = 0U;
        int32_t prev_res = qcom_flis_dispatch(&c->flis, c->fastrpc_heap_va, lhandle, lsc, lreq, &prev_len);
        if (c->flis.calls <= 6U || prev_res != 0) {
            WINSHENG_KLOG *lg = SnsGetLog();
            klog_str(lg, "ADSP_NEXT2: ctx="); klog_hex32(lg, lctx);
            klog_str(lg, " h="); klog_hex32(lg, lhandle);
            klog_str(lg, " sc="); klog_hex32(lg, lsc);
            klog_str(lg, " req="); klog_u32(lg, lreq);
            klog_str(lg, " res="); klog_hex32(lg, (uint32_t)prev_res);
            klog_str(lg, " olen="); klog_u32(lg, prev_len);
            klog_nl(lg);
            SnsFlushLog();
        }
        if (prev_len > 0U) {
            clean_to_poc(c->fastrpc_heap_va + FLIS_PREV_OFF, prev_len);
        }
        if (qcom_flis_build_next2(&c->flis, c->fastrpc_heap_va, c->fastrpc_heap_pa,
                                  103, QCOM_FASTRPC_PD_SENSORS, lctx, prev_res, prev_len, &c->fastrpc_msg) == 0) {
            clean_to_poc(c->fastrpc_heap_va + FLIS_META_OFF, QCOM_FASTRPC_PAGE_SIZE);
            c->fastrpc_tx_pending = 1U;
        }
        return;
    }

    uint32_t w0 = 0, w1 = 0;
    if (c->fastrpc_dma_va && c->fastrpc_out0_off + 8U <= QCOM_FASTRPC_PAGE_SIZE) {
        clean_to_poc(c->fastrpc_dma_va, QCOM_FASTRPC_PAGE_SIZE);
        const uint32_t *out0 = (const uint32_t *)(c->fastrpc_dma_va + c->fastrpc_out0_off);
        w0 = out0[0]; w1 = out0[1];
    }
    WINSHENG_KLOG *lg = SnsGetLog();
    klog_str(lg, "ADSP_FASTRPC_RSP: stage="); klog_u32(lg, st);
    klog_str(lg, " ctx="); klog_hex32(lg, (uint32_t)rctx);
    klog_str(lg, " rv="); klog_hex32(lg, (uint32_t)rv);
    if (st == 7U) { klog_str(lg, " o0="); klog_hex32(lg, w0); klog_str(lg, " o1="); klog_hex32(lg, w1); }
    klog_nl(lg);
    SnsFlushLog();

    if (st == 1U) {
        c->fastrpc_stage = 2U; /* wait for sensor_pd servloc_ans >= 7 */
    } else if (st == 4U && rv == 0) {
        fastrpc_queue_stage(c, 6U); /* adsp_listener_init2 (handle=3) */
    } else if (st == 6U && rv == 0) {
        fastrpc_queue_stage(c, 7U); /* remotectl_open("adsp_default_listener") */
    } else if (st == 7U && rv == 0 && w1 == 0U) {
        c->fastrpc_h_def = w0;
        fastrpc_queue_stage(c, 8U); /* adsp_default_listener_register */
    } else if (st == 8U && rv == 0) {
        qcom_flis_init(&c->flis, adsp_tftp_read_cb, adsp_tftp_free_cb,
                       adsp_fs_stat_cb, adsp_fs_list_dir_cb, adsp_flis_log_cb, c);
        fastrpc_queue_stage(c, 9U); /* enter reverse-RPC next2 loop! */
    } else {
        c->fastrpc_stage = 10U;
    }
}

static void pump_tx(SNS_ADSP_CTX *c) {
    if (!c->glink_ready) return;
    if (c->ipcrtr_ch && c->ipcrtr_ch->up) {
        while (c->tx_count > 0U) {
            int rc = qcom_glink_send(&c->glink, c->ipcrtr_ch, c->tx_q[c->tx_head], c->tx_len[c->tx_head]);
            if (rc != QcomGlinkOk) break;
            c->tx_head = (c->tx_head + 1U) % 64U;
            c->tx_count--;
        }
    }
    if (c->fastrpc_ch && c->fastrpc_ch->up && c->fastrpc_tx_pending) {
        int rc = qcom_glink_send(&c->glink, c->fastrpc_ch, &c->fastrpc_msg, (uint32_t)sizeof(c->fastrpc_msg));
        if (rc == QcomGlinkOk) {
            c->fastrpc_tx_pending = 0U;
            if (c->fastrpc_stage != 9U || c->flis.calls < 2U) {
                WINSHENG_KLOG *lg = SnsGetLog();
                klog_str(lg, "ADSP_FASTRPC_TX: stage="); klog_u32(lg, c->fastrpc_stage);
                klog_str(lg, " pa="); klog_hex32(lg, (uint32_t)c->fastrpc_msg.addr);
                klog_str(lg, " sc="); klog_hex32(lg, c->fastrpc_msg.sc);
                klog_nl(lg);
                SnsFlushLog();
            }
        }
    }
}

static void service_smp2p(SNS_ADSP_CTX *c, uint32_t *slave_val_out) {
    if (!c->smp2p.in) {
        volatile uint8_t *in = smem_get_item(c, SMEM_ITEM_SMP2P_IN, NULL);
        if (in) c->smp2p.in = (volatile uint32_t *)in;
    }
    if (!c->smp2p.in) return;
    uint32_t val = 0, chg = 0;
    if (qcom_smp2p_service(&c->smp2p, "slave-kernel", &val, &chg)) {
        ipcc_ring(c, QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P);
    }
    if (slave_val_out) *slave_val_out = val;
    if ((val & (1U << 2)) && !c->handed_over) {
        c->handed_over = TRUE;
        /* Keep ADSP proxy rail votes (lcx/lmx) latched just like QcomAudio; never write
         * lcx=0/lmx=0 via unlocked APPS RSC DRV2 TCS0 while GPU/BT/Camera share TCS0. */
        c->placed_proxy_votes = FALSE;
    }
}

static VOID SnsAdspThread(PVOID Ctx) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)Ctx;
    WINSHENG_KLOG *lg = SnsGetLog();
    /* Wait 2.5s so WinQcomAudio finishes its brief boot SMEM GLink probe & closes lcid=1 first
     * (prevents SMEM GLink FIFO / IPCRTR lcid=1 collision and ensures exclusive QRTR/TFTP ownership). */
    sleep_ms(2500);
    if (__atomic_load_n(&c->stop_req, __ATOMIC_ACQUIRE)) {
        PsTerminateSystemThread(STATUS_SUCCESS);
        return;
    }
    klog_str(lg, "ADSP_THREAD: start\r\n"); SnsFlushLog();

    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)PA_SMEM;        c->smem_va  = (volatile uint8_t *)MmMapIoSpace(pa, SZ_SMEM, MmNonCached);
    pa.QuadPart = (LONGLONG)PA_TCSR_MUTEX3; c->mutex_va = (volatile uint8_t *)MmMapIoSpace(pa, 0x1000U, MmNonCached);
    pa.QuadPart = (LONGLONG)PA_IPCC;        c->ipcc_va  = (volatile uint8_t *)MmMapIoSpace(pa, 0x1000U, MmNonCached);
    pa.QuadPart = (LONGLONG)PA_AOSS_QMP;    c->aoss_va  = (volatile uint8_t *)MmMapIoSpace(pa, 0x1000U, MmNonCached);
    pa.QuadPart = (LONGLONG)PA_APPS_RSC;    c->rsc_va   = (volatile uint8_t *)MmMapIoSpace(pa, SZ_APPS_RSC, MmNonCached);

    if (!c->smem_va || !c->mutex_va || !c->ipcc_va || !c->aoss_va || !c->rsc_va) {
        klog_str(lg, "ADSP_INIT: MMIO map failed\r\n"); SnsFlushLog();
        PsTerminateSystemThread(STATUS_UNSUCCESSFUL);
        return;
    }
    klog_str(lg, "ADSP_STEP: mmio_ok\r\n"); SnsFlushLog();

    /* Enable IPCC RX signals for LPASS SMP2P, LPASS GLINK, AOP QMP */
    wr32(c->ipcc_va, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P));
    wr32(c->ipcc_va, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP));
    wr32(c->ipcc_va, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));

    /* Parse CMD-DB for lcx.lvl / lmx.lvl */
    uint8_t *db = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, SZ_CMD_DB, SNS_POOL_TAG);
    if (db) {
        pa.QuadPart = (LONGLONG)PA_CMD_DB;
        volatile uint8_t *dbva = (volatile uint8_t *)MmMapIoSpace(pa, SZ_CMD_DB, MmNonCached);
        if (dbva) {
            for (uint32_t i = 0; i < SZ_CMD_DB; i += 4U) {
                uint32_t w = rd32(dbva, i);
                db[i]=w&0xFF; db[i+1]=(w>>8)&0xFF; db[i+2]=(w>>16)&0xFF; db[i+3]=(w>>24)&0xFF;
            }
            MmUnmapIoSpace((PVOID)dbva, SZ_CMD_DB);
            c->rsc_layout = qcom_rsc_layout(rd32(c->rsc_va, 0));
            if (qcom_cmd_db_find(db, SZ_CMD_DB, "xo.lvl", &c->xo_res) == 0) c->has_xo = TRUE;
            if (qcom_cmd_db_find(db, SZ_CMD_DB, "lcx.lvl", &c->lcx_res) == 0 &&
                qcom_cmd_db_find(db, SZ_CMD_DB, "lmx.lvl", &c->lmx_res) == 0) {
                c->has_rails = TRUE;
            }
            if (qcom_cmd_db_find(db, SZ_CMD_DB, "ldob1", &c->ldob1_res) == 0) c->has_ldob1 = TRUE;
        }
        ExFreePoolWithTag(db, SNS_POOL_TAG);
    }

    c->smem.base = c->smem_va;
    c->smem.size = SZ_SMEM;
    if (qcom_smem_partition(&c->smem, QCOM_SMEM_HOST_APPS, SMEM_REMOTE_ADSP, &c->part) != QcomSmemOk) {
        klog_str(lg, "ADSP_INIT: SMEM APPS-ADSP partition missing\r\n"); SnsFlushLog();
        PsTerminateSystemThread(STATUS_UNSUCCESSFUL);
        return;
    }

    /* Check if ADSP is already live (idempotent — e.g. already booted by WinQcomAudio) */
    uint32_t slave_val = 0;
    BOOLEAN already_up = FALSE;
    uint32_t rx_exist_sz = 0;
    if (smem_get_item(c, SMEM_ITEM_GLINK_RX, &rx_exist_sz) && rx_exist_sz >= 4096U) {
        already_up = TRUE;
    }
    volatile uint8_t *in_existing = smem_get_item(c, SMEM_ITEM_SMP2P_IN, NULL);
    if (!already_up && in_existing && qcom_smp2p_check_in((volatile uint32_t *)in_existing, 0, SMEM_REMOTE_ADSP) == 0) {
        QcomSmp2p tmp; for (size_t i = 0; i < sizeof(tmp); i++) ((uint8_t *)&tmp)[i] = 0;
        tmp.in = (volatile uint32_t *)in_existing; tmp.local_pid = 0; tmp.remote_pid = SMEM_REMOTE_ADSP;
        int idx = qcom_smp2p_find_in(&tmp, "slave-kernel");
        if (idx >= 0 && (qcom_smp2p_in_value(&tmp, idx) & (1U << 1))) already_up = TRUE;
    }

    /* Setup outbound SMP2P item 429 */
    (void)smem_alloc_item(c, SMEM_ITEM_SMP2P_OUT, QCOM_SMP2P_ITEM_BYTES);
    volatile uint8_t *p2p_out = smem_get_item(c, SMEM_ITEM_SMP2P_OUT, NULL);
    if (p2p_out) {
        qcom_smp2p_init_out(&c->smp2p, (volatile uint32_t *)p2p_out, 0, SMEM_REMOTE_ADSP);
        (void)qcom_smp2p_add_entry(&c->smp2p, "master-kernel");
    }

    if (already_up) {
        /* ADSP & SMEM GLink FIFO (items 478/479/480) are already live and owned by QcomAudio.
         * Never zero desc[0..3] or share raw SMEM ring pointers across two independent drivers! */
        klog_str(lg, "ADSP_INIT: ADSP already owned by QcomAudio; yielding SMEM GLink (Hall+FPC stay active)\r\n");
        SnsFlushLog();
        PsTerminateSystemThread(STATUS_SUCCESS);
        return;
    }

    if (!already_up) {
        rpmh_vote_adsp(c, TRUE);
        c->placed_proxy_votes = TRUE;
        BOOLEAN qmp_ok = send_aoss_qmp_adsp_on(c);
        uint32_t dtb_st = 0, adsp_st = 0;
        int64_t dtb_x0 = 0, adsp_x0 = 0;
        uint64_t dtb_x1 = 0, adsp_x1 = 0;
        PVOID dtbMetaVa = NULL, adspMetaVa = NULL;
        SIZE_T dtbMetaSz = 0, adspMetaSz = 0;
        BOOLEAN dtb_ok  = pil_boot_split_elf(L"adsp_dtb", PAS_ADSP_DTB, PA_ADSP_DTB_CARVE, SZ_ADSP_DTB_CARVE,
                                             &dtbMetaVa, &dtbMetaSz, &dtb_st, &dtb_x0, &dtb_x1);
        BOOLEAN adsp_ok = dtb_ok ? pil_boot_split_elf(L"adsp", PAS_ADSP, PA_ADSP_CARVE, SZ_ADSP_CARVE,
                                                      &adspMetaVa, &adspMetaSz, &adsp_st, &adsp_x0, &adsp_x1) : FALSE;
        if (adspMetaVa) MmFreeContiguousMemorySpecifyCache(adspMetaVa, adspMetaSz, MmNonCached);
        if (dtbMetaVa)  MmFreeContiguousMemorySpecifyCache(dtbMetaVa, dtbMetaSz, MmNonCached);
        klog_str(lg, "ADSP_PIL: qmp="); klog_u32(lg, qmp_ok ? 1U : 0U);
        klog_str(lg, " xo="); klog_u32(lg, c->has_xo ? 1U : 0U);
        klog_str(lg, " rails="); klog_u32(lg, c->has_rails ? 1U : 0U);
        klog_str(lg, " ldob1="); klog_u32(lg, c->has_ldob1 ? 1U : 0U);
        klog_str(lg, " dtb="); klog_u32(lg, dtb_ok ? 1U : 0U);
        klog_str(lg, "(st="); klog_u32(lg, dtb_st);
        klog_str(lg, ",x0="); klog_hex32(lg, (uint32_t)dtb_x0);
        klog_str(lg, ",x1="); klog_hex32(lg, (uint32_t)dtb_x1);
        klog_str(lg, ") adsp="); klog_u32(lg, adsp_ok ? 1U : 0U);
        klog_str(lg, "(st="); klog_u32(lg, adsp_st);
        klog_str(lg, ",x0="); klog_hex32(lg, (uint32_t)adsp_x0);
        klog_str(lg, ",x1="); klog_hex32(lg, (uint32_t)adsp_x1);
        klog_str(lg, ")");
        klog_nl(lg); SnsFlushLog();

        if (!adsp_ok) {
            rpmh_vote_adsp(c, FALSE);
            PsTerminateSystemThread(STATUS_UNSUCCESSFUL);
            return;
        }
        /* Wait interrupt-driven up to 6s for SMP2P READY (bit 1) */
        for (int w = 0; w < 30 && !__atomic_load_n(&c->stop_req, __ATOMIC_ACQUIRE); w++) {
            service_smp2p(c, &slave_val);
            if (slave_val & (1U << 1)) break;
            (void)wait_ipcc_events(c, 200);
        }
        klog_str(lg, "ADSP_SMP2P: slave="); klog_hex32(lg, slave_val);
        klog_str(lg, " irqs="); klog_u32(lg, c->ipcc_irq_cnt);
        klog_nl(lg); SnsFlushLog();
    }

    /* Setup SMEM GLink items 478 (desc), 479 (TX 16KB), 480 (RX) */
    (void)smem_alloc_item(c, SMEM_ITEM_GLINK_DESC, 16U);
    (void)smem_alloc_item(c, SMEM_ITEM_GLINK_TX, GLINK_FIFO_BYTES);
    volatile uint32_t *desc = (volatile uint32_t *)smem_get_item(c, SMEM_ITEM_GLINK_DESC, NULL);
    volatile uint8_t  *txf  = smem_get_item(c, SMEM_ITEM_GLINK_TX, NULL);
    if (!desc || !txf) {
        klog_str(lg, "ADSP_GLINK: desc/tx alloc failed\r\n"); SnsFlushLog();
        PsTerminateSystemThread(STATUS_UNSUCCESSFUL);
        return;
    }

    QcomGlinkFifo tf = { &desc[1], &desc[0], txf, GLINK_FIFO_BYTES };
    QcomGlinkFifo rf = { &desc[3], &desc[2], NULL, 0U };
    qcom_glink_init(&c->glink, tf, rf, kick_glink_cb, c);
    sns_als_engine_init(&c->als_eng, adsp_qrtr_send_cb, c, adsp_als_lux_cb, adsp_als_log_cb, c);
    c->als_eng.on_str = adsp_als_str_cb;

    /* Register kernel-mode Qualcomm TFTP-over-QRTR server (svc 4096) with EXACT libqrtr encoding:
     * instance_field = (instance << 8) | version, where tqftpserv uses version=1!
     * 0x0001 (MPSS/default), 0x0101 (ADSP), 0x0201 (SLPI/SENSORS), 0x0301 (CDSP), plus raw 0..3. */
    qcom_tftp_init(&c->tftp, &c->als_eng.qrtr, adsp_tftp_read_cb, adsp_tftp_free_cb, adsp_tftp_log_cb, c);
    (void)qcom_qrtr_add_service(&c->als_eng.qrtr, QCOM_TFTP_SVC_ID, 0x0001U, QCOM_TFTP_LISTEN_PORT0, adsp_tftp_qrtr_rx, c);
    (void)qcom_qrtr_add_service(&c->als_eng.qrtr, QCOM_TFTP_SVC_ID, 0x0101U, QCOM_TFTP_LISTEN_PORT1, adsp_tftp_qrtr_rx, c);
    (void)qcom_qrtr_add_service(&c->als_eng.qrtr, QCOM_TFTP_SVC_ID, 0x0201U, QCOM_TFTP_LISTEN_PORT2, adsp_tftp_qrtr_rx, c);
    (void)qcom_qrtr_add_service(&c->als_eng.qrtr, QCOM_TFTP_SVC_ID, 0x0301U, QCOM_TFTP_LISTEN_PORT3, adsp_tftp_qrtr_rx, c);
    (void)qcom_qrtr_add_service(&c->als_eng.qrtr, QCOM_TFTP_SVC_ID, 0x0000U, QCOM_TFTP_LISTEN_PORT0 + 1U, adsp_tftp_qrtr_rx, c);
    (void)qcom_qrtr_add_service(&c->als_eng.qrtr, QCOM_TFTP_SVC_ID, 0x0002U, QCOM_TFTP_LISTEN_PORT2 + 1U, adsp_tftp_qrtr_rx, c);

    QcomGlinkClient gcli = { glink_state_cb, glink_rx_cb };
    c->ipcrtr_ch = qcom_glink_channel(&c->glink, "IPCRTR", 1200U, 16U, c->rx_intents, &gcli, c, 0);

    /*
     * FastRPC ("fastrpcglink-apps-dsp") disabled until SM8550 ADSP compute-cb SMMU
     * IOVA mapping + qcom_scm_assign_mem(VMID_LPASS) is implemented (matching mainline
     * drivers/misc/fastrpc.c). Passing raw unmapped HLOS physical addresses to ADSP
     * sensor_pd triggers an XPU/SMMU violation and full-SoC TZ hard reset at ~56s.
     */
    if (0) {
        PHYSICAL_ADDRESS lo, hi, bd;
        lo.QuadPart = 0; hi.QuadPart = 0xFFFFFFFFULL; bd.QuadPart = 0;
        void *fva = MmAllocateContiguousMemorySpecifyCache(QCOM_FASTRPC_PAGE_SIZE, lo, hi, bd, MmNonCached);
        if (fva) {
            c->fastrpc_dma_va = (uint8_t *)fva;
            c->fastrpc_dma_pa = (uint64_t)MmGetPhysicalAddress(fva).QuadPart;
        }
        void *hva = MmAllocateContiguousMemorySpecifyCache(FASTRPC_HEAP_BYTES, lo, hi, bd, MmNonCached);
        if (hva) {
            c->fastrpc_heap_va = (uint8_t *)hva;
            c->fastrpc_heap_pa = (uint64_t)MmGetPhysicalAddress(hva).QuadPart;
        }
        QcomGlinkClient fcli = { fastrpc_state_cb, fastrpc_rx_cb };
        c->fastrpc_ch = qcom_glink_channel(&c->glink, "fastrpcglink-apps-dsp", 256U, 4U, c->fastrpc_rx, &fcli, c, 0);
        klog_str(lg, "ADSP_FASTRPC_REG: ch="); klog_u32(lg, c->fastrpc_ch ? 1U : 0U);
        klog_str(lg, " pa="); klog_hex32(lg, (uint32_t)c->fastrpc_dma_pa);
        klog_str(lg, " heap="); klog_hex32(lg, (uint32_t)c->fastrpc_heap_pa);
        klog_nl(lg); SnsFlushLog();
    }
    c->glink_ready = TRUE;

    /* Kick initial GLink VERSION */
    qcom_glink_poll(&c->glink);
    pump_tx(c);

    /* Main interrupt-driven event loop (ZERO polling!) */
    size_t prev_unk_len = 0;
    while (!__atomic_load_n(&c->stop_req, __ATOMIC_ACQUIRE)) {
        uint32_t ev = wait_ipcc_events(c, 5000);
        if (__atomic_load_n(&c->stop_req, __ATOMIC_ACQUIRE)) break;
        if (ev & (EV_SMP2P | EV_GLINK)) service_smp2p(c, &slave_val);
        if (!c->glink.rx.data) {
            uint32_t rx_sz = 0;
            volatile uint8_t *rx = smem_get_item(c, SMEM_ITEM_GLINK_RX, &rx_sz);
            if (rx && rx_sz) qcom_glink_set_rx(&c->glink, rx, rx_sz);
        }
        qcom_glink_poll(&c->glink);
        if (c->fastrpc_stage == 2U && c->als_eng.servloc_ans >= 7U && !c->fastrpc_tx_pending) {
            /* sensor_pd has now booted (SERVLOC_ANS >= 7): attach SENSORS_PD (pd=2) */
            fastrpc_queue_stage(c, 4U);
        }
        pump_tx(c);
        size_t ulen = 0;
        while (ulen < sizeof(c->glink.unknown_names) && c->glink.unknown_names[ulen]) ulen++;
        if (ulen > prev_unk_len) {
            prev_unk_len = ulen;
            klog_str(lg, "ADSP_GLINK_CHANS: "); klog_str(lg, c->glink.unknown_names); klog_nl(lg);
            SnsFlushLog();
        }
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID NTAPI SnsAdspOwnerCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)CallbackContext;
    (void)Argument2;
    if (!c || (uintptr_t)Argument1 == 0U) return;
    /* QcomAudio is claiming exclusive SMEM GLink ownership for 6-speaker AudioReach playback:
     * cleanly stop our ADSP worker so two drivers never fight over SMEM items 478/479/480! */
    __atomic_store_n(&c->stop_req, 1, __ATOMIC_RELEASE);
    __atomic_fetch_or(&c->ev_bits, EV_STOP, __ATOMIC_RELEASE);
    if (c->ipcc_va) {
        wr32(c->ipcc_va, QCOM_IPCC_RECV_DISABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P));
        wr32(c->ipcc_va, QCOM_IPCC_RECV_DISABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP));
    }
    KeSetEvent(&c->ipcc_evt, IO_NO_INCREMENT, FALSE);
}

PVOID SnsAdspStart(void *owner_ext, PDEVICE_OBJECT pdo, ULONG vec, KIRQL irql,
                   ULONG mode, KAFFINITY aff, BOOLEAN share, NTSTATUS *irq_st_out) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(SNS_ADSP_CTX), SNS_POOL_TAG);
    if (!c) return NULL;
    for (size_t i = 0; i < sizeof(*c); i++) ((uint8_t *)c)[i] = 0;
    c->owner_ext = owner_ext;
    KeInitializeDpc(&c->ipcc_dpc, SnsIpccDpc, c);
    KeInitializeEvent(&c->ipcc_evt, SynchronizationEvent, FALSE);

    /* Register SMEM GLink ownership handover listener for QcomAudio */
    {
        UNICODE_STRING cbName;
        OBJECT_ATTRIBUTES oa;
        RtlInitUnicodeString(&cbName, L"\\Callback\\WinShengAdspOwner");
        InitializeObjectAttributes(&oa, &cbName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&c->owner_cb_obj, &oa, TRUE, TRUE)) && c->owner_cb_obj) {
            c->owner_cb_reg = ExRegisterCallback(c->owner_cb_obj, SnsAdspOwnerCb, c);
        }
    }

    /* Connect IPCC GIC_SPI 229 (GSIV 0x105) via CONNECT_FULLY_SPECIFIED */
    IO_CONNECT_INTERRUPT_PARAMETERS p;
    for (size_t i = 0; i < sizeof(p); i++) ((uint8_t *)&p)[i] = 0;
    p.Version = CONNECT_FULLY_SPECIFIED;
    p.FullySpecified.PhysicalDeviceObject = pdo;
    p.FullySpecified.InterruptObject = &c->ipcc_irq_obj;
    p.FullySpecified.ServiceRoutine = SnsIpccIsr;
    p.FullySpecified.ServiceContext = c;
    p.FullySpecified.SynchronizeIrql = irql;
    p.FullySpecified.ShareVector = share;
    p.FullySpecified.Vector = vec;
    p.FullySpecified.Irql = irql;
    p.FullySpecified.InterruptMode = mode;
    p.FullySpecified.ProcessorEnableMask = aff;
    NTSTATUS ist = IoConnectInterruptEx(&p);
    if (irq_st_out) *irq_st_out = ist;

    HANDLE th = NULL;
    if (NT_SUCCESS(PsCreateSystemThread(&th, 0x001F03FFU, NULL, NULL, NULL, SnsAdspThread, c))) {
        (void)ObReferenceObjectByHandle(th, 0x00100000U, NULL, KernelMode, &c->thread_obj, NULL);
        ZwClose(th);
    }
    return c;
}

VOID SnsAdspStop(PVOID handle) {
    SNS_ADSP_CTX *c = (SNS_ADSP_CTX *)handle;
    if (!c) return;
    __atomic_store_n(&c->stop_req, 1, __ATOMIC_RELEASE);
    __atomic_fetch_or(&c->ev_bits, EV_STOP, __ATOMIC_RELEASE);
    KeSetEvent(&c->ipcc_evt, IO_NO_INCREMENT, FALSE);
    if (c->thread_obj) {
        KeWaitForSingleObject(c->thread_obj, Executive, KernelMode, FALSE, NULL);
        ObfDereferenceObject(c->thread_obj);
        c->thread_obj = NULL;
    }
    if (c->owner_cb_reg) {
        ExUnregisterCallback(c->owner_cb_reg);
        c->owner_cb_reg = NULL;
    }
    if (c->owner_cb_obj) {
        ObfDereferenceObject(c->owner_cb_obj);
        c->owner_cb_obj = NULL;
    }
    if (c->ipcc_irq_obj) {
        IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_FULLY_SPECIFIED, { c->ipcc_irq_obj } };
        IoDisconnectInterruptEx(&d);
        c->ipcc_irq_obj = NULL;
    }
    if (c->fastrpc_heap_va) {
        MmFreeContiguousMemorySpecifyCache(c->fastrpc_heap_va, FASTRPC_HEAP_BYTES, MmNonCached);
        c->fastrpc_heap_va = NULL;
    }
    if (c->fastrpc_dma_va) {
        MmFreeContiguousMemorySpecifyCache(c->fastrpc_dma_va, QCOM_FASTRPC_PAGE_SIZE, MmNonCached);
        c->fastrpc_dma_va = NULL;
    }
    if (c->smem_va)  MmUnmapIoSpace((PVOID)c->smem_va, SZ_SMEM);
    if (c->mutex_va) MmUnmapIoSpace((PVOID)c->mutex_va, 0x1000U);
    if (c->ipcc_va)  MmUnmapIoSpace((PVOID)c->ipcc_va, 0x1000U);
    if (c->aoss_va)  MmUnmapIoSpace((PVOID)c->aoss_va, 0x1000U);
    if (c->rsc_va)   MmUnmapIoSpace((PVOID)c->rsc_va, SZ_APPS_RSC);
    ExFreePoolWithTag(c, SNS_POOL_TAG);
}
