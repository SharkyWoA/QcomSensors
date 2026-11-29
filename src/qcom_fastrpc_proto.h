/*
 * qcom_fastrpc_proto.h - Freestanding C11 Linux mainline drivers/misc/fastrpc.c wire protocol
 * for SM8550 ADSP "fastrpcglink-apps-dsp" channel (SENSORS_PD attach + static sensorspd spawn).
 */
#ifndef QCOM_FASTRPC_PROTO_H
#define QCOM_FASTRPC_PROTO_H

#include <stdint.h>
#include <stddef.h>

#define QCOM_FASTRPC_INIT_HANDLE              1U
#define QCOM_FASTRPC_RMID_INIT_ATTACH         0U
#define QCOM_FASTRPC_RMID_INIT_CREATE_STATIC  8U
#define QCOM_FASTRPC_PD_ROOT                  0U
#define QCOM_FASTRPC_PD_USER                  1U
#define QCOM_FASTRPC_PD_SENSORS               2U
#define QCOM_FASTRPC_ALIGN                    128U
#define QCOM_FASTRPC_MAX_FDLIST               16U
#define QCOM_FASTRPC_MAX_CRCLIST              64U
#define QCOM_FASTRPC_PAGE_SIZE                4096U

#define QCOM_FASTRPC_SCALARS(method, inbufs, outbufs) \
    ((((uint32_t)(method) & 0x1FU) << 24) | (((uint32_t)(inbufs) & 0xFFU) << 16) | (((uint32_t)(outbufs) & 0xFFU) << 8))

typedef struct __attribute__((packed)) {
    uint64_t pv;
    uint64_t len;
} QCOM_FASTRPC_REMOTE_BUF;

typedef struct __attribute__((packed)) {
    uint32_t num;
    uint32_t pgidx;
} QCOM_FASTRPC_INVOKE_BUF;

typedef struct __attribute__((packed)) {
    uint64_t addr;
    uint64_t size;
} QCOM_FASTRPC_PHY_PAGE;

typedef struct __attribute__((packed)) {
    int32_t  client_id;
    int32_t  tid;
    uint64_t ctx;
    uint32_t handle;
    uint32_t sc;
    uint64_t addr;
    uint64_t size;
} QCOM_FASTRPC_MSG;

typedef struct __attribute__((packed)) {
    uint64_t ctx;
    int32_t  retval;
} QCOM_FASTRPC_INVOKE_RSP;

typedef struct __attribute__((packed)) {
    int32_t  client_id;
    uint32_t namelen;
    uint32_t pageslen;
} QCOM_FASTRPC_STATIC_INBUF;

static inline uint32_t qcom_fastrpc_align_up(uint32_t v, uint32_t a) {
    return (v + a - 1U) & ~(a - 1U);
}

static inline uint32_t qcom_fastrpc_meta_size(uint32_t nscalars) {
    return (uint32_t)(
        (sizeof(QCOM_FASTRPC_REMOTE_BUF) + sizeof(QCOM_FASTRPC_INVOKE_BUF) + sizeof(QCOM_FASTRPC_PHY_PAGE)) * nscalars +
        sizeof(uint64_t) * QCOM_FASTRPC_MAX_FDLIST +
        sizeof(uint32_t) * QCOM_FASTRPC_MAX_CRCLIST +
        sizeof(uint32_t));
}

/*
 * Build a 1-arg FASTRPC_RMID_INIT_ATTACH message for SENSORS_PD (pd=2) matching
 * Linux drivers/misc/fastrpc.c::fastrpc_init_attach().
 */
static inline int qcom_fastrpc_build_attach_pd(
    uint8_t *page_va, uint64_t page_pa, uint32_t seq, int32_t client_id, uint32_t pd, QCOM_FASTRPC_MSG *out_msg)
{
    if (!page_va || !page_pa || !out_msg || (page_pa & (QCOM_FASTRPC_PAGE_SIZE - 1U)) != 0U) return -1;
    for (uint32_t i = 0; i < QCOM_FASTRPC_PAGE_SIZE; i++) page_va[i] = 0;

    uint32_t metalen = qcom_fastrpc_meta_size(1U);
    uint32_t arg_off = qcom_fastrpc_align_up(metalen, QCOM_FASTRPC_ALIGN);
    if (arg_off + 16U > QCOM_FASTRPC_PAGE_SIZE) return -1;

    QCOM_FASTRPC_REMOTE_BUF *rpra = (QCOM_FASTRPC_REMOTE_BUF *)page_va;
    QCOM_FASTRPC_INVOKE_BUF *list = (QCOM_FASTRPC_INVOKE_BUF *)(rpra + 1);
    QCOM_FASTRPC_PHY_PAGE   *pgs  = (QCOM_FASTRPC_PHY_PAGE *)(list + 1);

    /* SM8550 fastrpc.c (default_soc_data.sid_pos = 32): prepend compute-cb@3 reg (sid=3) into bits [63:32] */
    uint64_t iova = (3ULL << 32) | (page_pa & 0xFFFFFFFFULL);

    rpra[0].pv  = (uint64_t)arg_off;
    rpra[0].len = sizeof(int32_t);
    list[0].num = 1U;
    list[0].pgidx = 0U;
    pgs[0].addr = iova;
    pgs[0].size = QCOM_FASTRPC_PAGE_SIZE;

    *(int32_t *)(page_va + arg_off) = client_id;

    out_msg->client_id = 0; /* kernel invoke */
    out_msg->tid       = 1;
    out_msg->ctx       = ((uint64_t)(seq ? seq : 1U) << 16) | (uint64_t)(pd & 0x3U);
    out_msg->handle    = QCOM_FASTRPC_INIT_HANDLE;
    out_msg->sc        = QCOM_FASTRPC_SCALARS(QCOM_FASTRPC_RMID_INIT_ATTACH, 1U, 0U);
    out_msg->addr      = iova;
    out_msg->size      = QCOM_FASTRPC_PAGE_SIZE;
    return 0;
}

static inline int qcom_fastrpc_build_attach_sns(
    uint8_t *page_va, uint64_t page_pa, uint32_t seq, int32_t client_id, QCOM_FASTRPC_MSG *out_msg)
{
    return qcom_fastrpc_build_attach_pd(page_va, page_pa, seq, client_id, QCOM_FASTRPC_PD_SENSORS, out_msg);
}

/*
 * Build a 3-arg FASTRPC_RMID_INIT_CREATE_STATIC message for static PD name (e.g. "sensorspd")
 * matching Linux drivers/misc/fastrpc.c::fastrpc_init_create_static_process().
 */
static inline int qcom_fastrpc_build_create_static(
    uint8_t *page_va, uint64_t page_pa, uint32_t seq, int32_t client_id,
    const char *pd_name, uint64_t heap_pa, uint64_t heap_sz, QCOM_FASTRPC_MSG *out_msg)
{
    if (!page_va || !page_pa || !pd_name || !out_msg || (page_pa & (QCOM_FASTRPC_PAGE_SIZE - 1U)) != 0U) return -1;
    uint32_t nlen = 0;
    while (pd_name[nlen] && nlen < 63U) nlen++;
    nlen++; /* include NUL terminator */

    for (uint32_t i = 0; i < QCOM_FASTRPC_PAGE_SIZE; i++) page_va[i] = 0;

    uint32_t metalen = qcom_fastrpc_meta_size(3U);
    uint32_t off0 = qcom_fastrpc_align_up(metalen, QCOM_FASTRPC_ALIGN);
    uint32_t off1 = qcom_fastrpc_align_up(off0 + (uint32_t)sizeof(QCOM_FASTRPC_STATIC_INBUF), QCOM_FASTRPC_ALIGN);
    uint32_t off2 = qcom_fastrpc_align_up(off1 + nlen, QCOM_FASTRPC_ALIGN);
    if (off2 + sizeof(QCOM_FASTRPC_PHY_PAGE) > QCOM_FASTRPC_PAGE_SIZE) return -1;

    QCOM_FASTRPC_REMOTE_BUF *rpra = (QCOM_FASTRPC_REMOTE_BUF *)page_va;
    QCOM_FASTRPC_INVOKE_BUF *list = (QCOM_FASTRPC_INVOKE_BUF *)(rpra + 3);
    QCOM_FASTRPC_PHY_PAGE   *pgs  = (QCOM_FASTRPC_PHY_PAGE *)(list + 3);

    rpra[0].pv = off0; rpra[0].len = sizeof(QCOM_FASTRPC_STATIC_INBUF);
    rpra[1].pv = off1; rpra[1].len = nlen;
    rpra[2].pv = off2; rpra[2].len = sizeof(QCOM_FASTRPC_PHY_PAGE);

    uint64_t iova = (3ULL << 32) | (page_pa & 0xFFFFFFFFULL);
    for (uint32_t i = 0; i < 3U; i++) {
        list[i].num = 1U;
        list[i].pgidx = i;
        pgs[i].addr = iova;
        pgs[i].size = QCOM_FASTRPC_PAGE_SIZE;
    }

    QCOM_FASTRPC_STATIC_INBUF *inb = (QCOM_FASTRPC_STATIC_INBUF *)(page_va + off0);
    inb->client_id = client_id;
    inb->namelen   = nlen;
    inb->pageslen  = (heap_pa && heap_sz) ? 1U : 0U;

    for (uint32_t i = 0; i < nlen; i++) page_va[off1 + i] = (uint8_t)pd_name[i];

    QCOM_FASTRPC_PHY_PAGE *p2 = (QCOM_FASTRPC_PHY_PAGE *)(page_va + off2);
    p2->addr = heap_pa;
    p2->size = heap_sz;

    out_msg->client_id = 0;
    out_msg->tid       = 2;
    out_msg->ctx       = ((uint64_t)(seq ? seq : 2U) << 16) | (uint64_t)QCOM_FASTRPC_PD_USER;
    out_msg->handle    = QCOM_FASTRPC_INIT_HANDLE;
    out_msg->sc        = QCOM_FASTRPC_SCALARS(QCOM_FASTRPC_RMID_INIT_CREATE_STATIC, 3U, 0U);
    out_msg->addr      = iova;
    out_msg->size      = QCOM_FASTRPC_PAGE_SIZE;
    return 0;
}

static inline int qcom_fastrpc_parse_rsp(const uint8_t *data, uint32_t len, uint64_t *out_ctx, int32_t *out_ret) {
    if (!data || len < sizeof(QCOM_FASTRPC_INVOKE_RSP)) return -1;
    const QCOM_FASTRPC_INVOKE_RSP *r = (const QCOM_FASTRPC_INVOKE_RSP *)data;
    if (out_ctx) *out_ctx = r->ctx;
    if (out_ret) *out_ret = r->retval;
    return 0;
}

/*
 * Build remotectl_open(name, &out_handle, dlerr[128], 128, &dlerr_code)
 * Matches quic/fastrpc/src/remotectl_stub.c (handle=0, mid=0, in=2, out=2).
 * Upon DSP reply (rv==0), out_handle is at *(uint32_t *)(page_va + out0_off) and dlerr at +4.
 */
static inline int qcom_fastrpc_build_remotectl_open(
    uint8_t *page_va, uint64_t page_pa, uint32_t seq, int32_t client_id, uint32_t pd,
    const char *name, uint32_t *out0_off_ret, QCOM_FASTRPC_MSG *out_msg)
{
    if (!page_va || !page_pa || !name || !out_msg || (page_pa & (QCOM_FASTRPC_PAGE_SIZE - 1U)) != 0U) return -1;
    uint32_t nlen = 0;
    while (name[nlen] && nlen < 63U) nlen++;
    nlen++; /* include NUL */
    const uint32_t dlerr_len = 128U;

    for (uint32_t i = 0; i < QCOM_FASTRPC_PAGE_SIZE; i++) page_va[i] = 0;

    uint32_t metalen = qcom_fastrpc_meta_size(4U);
    uint32_t off0 = qcom_fastrpc_align_up(metalen, QCOM_FASTRPC_ALIGN);
    uint32_t off1 = qcom_fastrpc_align_up(off0 + 8U, QCOM_FASTRPC_ALIGN);
    uint32_t off2 = qcom_fastrpc_align_up(off1 + nlen, QCOM_FASTRPC_ALIGN);
    uint32_t off3 = qcom_fastrpc_align_up(off2 + 8U, QCOM_FASTRPC_ALIGN);
    if (off3 + dlerr_len > QCOM_FASTRPC_PAGE_SIZE) return -1;

    QCOM_FASTRPC_REMOTE_BUF *rpra = (QCOM_FASTRPC_REMOTE_BUF *)page_va;
    QCOM_FASTRPC_INVOKE_BUF *list = (QCOM_FASTRPC_INVOKE_BUF *)(rpra + 4);
    QCOM_FASTRPC_PHY_PAGE   *pgs  = (QCOM_FASTRPC_PHY_PAGE *)(list + 4);

    rpra[0].pv = off0; rpra[0].len = 8U;         /* _primIn[2] = { nlen, dlerr_len } */
    rpra[1].pv = off1; rpra[1].len = nlen;       /* name */
    rpra[2].pv = off2; rpra[2].len = 8U;         /* _primROut[2] = { handle, dlerr } */
    rpra[3].pv = off3; rpra[3].len = dlerr_len;  /* dlerror string */

    uint64_t iova = (3ULL << 32) | (page_pa & 0xFFFFFFFFULL);
    for (uint32_t i = 0; i < 4U; i++) {
        list[i].num = 1U;
        list[i].pgidx = i;
        pgs[i].addr = iova;
        pgs[i].size = QCOM_FASTRPC_PAGE_SIZE;
    }

    uint32_t *primIn = (uint32_t *)(page_va + off0);
    primIn[0] = nlen;
    primIn[1] = dlerr_len;
    for (uint32_t i = 0; i < nlen; i++) page_va[off1 + i] = (uint8_t)name[i];

    if (out0_off_ret) *out0_off_ret = off2;

    out_msg->client_id = client_id;
    out_msg->tid       = client_id;
    out_msg->ctx       = ((uint64_t)(seq ? seq : 1U) << 16) | (uint64_t)(pd & 0x3U);
    out_msg->handle    = 0U; /* _const_remotectl_handle = 0 */
    out_msg->sc        = QCOM_FASTRPC_SCALARS(0U, 2U, 2U);
    out_msg->addr      = iova;
    out_msg->size      = QCOM_FASTRPC_PAGE_SIZE;
    return 0;
}

/* Build 0-arg FastRPC invoke (used for adsp_listener_init2 mid=3 and adsp_default_listener_register mid=0). */
static inline int qcom_fastrpc_build_invoke0(
    uint8_t *page_va, uint64_t page_pa, uint32_t seq, int32_t client_id, uint32_t pd,
    uint32_t handle, uint32_t mid, QCOM_FASTRPC_MSG *out_msg)
{
    if (!page_va || !page_pa || !out_msg || (page_pa & (QCOM_FASTRPC_PAGE_SIZE - 1U)) != 0U) return -1;
    for (uint32_t i = 0; i < QCOM_FASTRPC_PAGE_SIZE; i++) page_va[i] = 0;
    uint64_t iova = (3ULL << 32) | (page_pa & 0xFFFFFFFFULL);

    out_msg->client_id = client_id;
    out_msg->tid       = client_id;
    out_msg->ctx       = ((uint64_t)(seq ? seq : 1U) << 16) | (uint64_t)(pd & 0x3U);
    out_msg->handle    = handle;
    out_msg->sc        = QCOM_FASTRPC_SCALARS(mid, 0U, 0U);
    out_msg->addr      = iova;
    out_msg->size      = QCOM_FASTRPC_PAGE_SIZE;
    return 0;
}

/*
 * Build adsp_listener_next2(prevCtx, prevResult, prevbufs[0], &ctx, &handle, &sc, bufs[1024], &bufsLenReq)
 * Matches quic/fastrpc/src/adsp_listener_stub.c (mid=4, in=2, out=2).
 */
static inline int qcom_fastrpc_build_listener_next2(
    uint8_t *page_va, uint64_t page_pa, uint32_t seq, int32_t client_id, uint32_t pd,
    uint32_t h_lis, uint32_t prev_ctx, int32_t prev_res,
    uint32_t *out0_off_ret, uint32_t *outbuf_off_ret, QCOM_FASTRPC_MSG *out_msg)
{
    if (!page_va || !page_pa || !out_msg || (page_pa & (QCOM_FASTRPC_PAGE_SIZE - 1U)) != 0U) return -1;
    const uint32_t bufs_len = 1024U;
    for (uint32_t i = 0; i < QCOM_FASTRPC_PAGE_SIZE; i++) page_va[i] = 0;

    uint32_t metalen = qcom_fastrpc_meta_size(4U);
    uint32_t off0 = qcom_fastrpc_align_up(metalen, QCOM_FASTRPC_ALIGN);
    uint32_t off1 = qcom_fastrpc_align_up(off0 + 16U, QCOM_FASTRPC_ALIGN);
    uint32_t off2 = qcom_fastrpc_align_up(off1 + 16U, QCOM_FASTRPC_ALIGN);
    uint32_t off3 = qcom_fastrpc_align_up(off2 + 16U, QCOM_FASTRPC_ALIGN);
    if (off3 + bufs_len > QCOM_FASTRPC_PAGE_SIZE) return -1;

    QCOM_FASTRPC_REMOTE_BUF *rpra = (QCOM_FASTRPC_REMOTE_BUF *)page_va;
    QCOM_FASTRPC_INVOKE_BUF *list = (QCOM_FASTRPC_INVOKE_BUF *)(rpra + 4);
    QCOM_FASTRPC_PHY_PAGE   *pgs  = (QCOM_FASTRPC_PHY_PAGE *)(list + 4);

    /* _primIn[4] = { prevCtx, prevResult, prevbufsLen=0, bufsLen=1024 } */
    rpra[0].pv = off0; rpra[0].len = 16U;
    rpra[1].pv = 0;    rpra[1].len = 0U;        /* empty prevbufs */
    rpra[2].pv = off2; rpra[2].len = 16U;       /* _primROut[4] = { ctx, handle, sc, bufsLenReq } */
    rpra[3].pv = off3; rpra[3].len = bufs_len;  /* bufs */

    uint64_t iova = (3ULL << 32) | (page_pa & 0xFFFFFFFFULL);
    list[0].num = 1U; list[0].pgidx = 0U; pgs[0].addr = iova; pgs[0].size = QCOM_FASTRPC_PAGE_SIZE;
    list[1].num = 0U; list[1].pgidx = 1U; pgs[1].addr = 0;    pgs[1].size = 0;
    list[2].num = 1U; list[2].pgidx = 2U; pgs[2].addr = iova; pgs[2].size = QCOM_FASTRPC_PAGE_SIZE;
    list[3].num = 1U; list[3].pgidx = 3U; pgs[3].addr = iova; pgs[3].size = QCOM_FASTRPC_PAGE_SIZE;

    uint32_t *primIn = (uint32_t *)(page_va + off0);
    primIn[0] = prev_ctx;
    primIn[1] = (uint32_t)prev_res;
    primIn[2] = 0U;
    primIn[3] = bufs_len;

    if (out0_off_ret) *out0_off_ret = off2;
    if (outbuf_off_ret) *outbuf_off_ret = off3;

    out_msg->client_id = client_id;
    out_msg->tid       = client_id;
    out_msg->ctx       = ((uint64_t)(seq ? seq : 1U) << 16) | (uint64_t)(pd & 0x3U);
    out_msg->handle    = h_lis;
    out_msg->sc        = QCOM_FASTRPC_SCALARS(4U, 2U, 2U); /* mid=4 = next2 */
    out_msg->addr      = iova;
    out_msg->size      = QCOM_FASTRPC_PAGE_SIZE;
    return 0;
}

#endif
