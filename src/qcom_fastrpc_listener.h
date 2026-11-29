/*
 * qcom_fastrpc_listener.h - Freestanding C11 Qualcomm FastRPC adsp_listener_next2
 * reverse-RPC dispatcher (apps_remotectl + full apps_std + adspmsgd_apps) for SM8550 sensorspd.
 * Wire layout matches quic/fastrpc inc/listener_buf.h, apps_remotectl_skel.c, apps_std_skel.c.
 */
#ifndef QCOM_FASTRPC_LISTENER_H
#define QCOM_FASTRPC_LISTENER_H

#include <stdint.h>
#include <stddef.h>
#include "qcom_fastrpc_proto.h"

#define FLIS_META_OFF        0x00000U
#define FLIS_PREV_OFF        0x10000U
#define FLIS_PREV_CAP        0x10000U /* 64 KiB */
#define FLIS_IN_OFF          0x20000U
#define FLIS_IN_CAP          0x10000U /* 64 KiB */
#define FLIS_MAX_FILES       16U
#define FLIS_MAX_DIRS        8U
#define FLIS_MAX_ARGS        16U

#define FLIS_H_REMOTECTL     0U
#define FLIS_H_APPS_STD      0x10U
#define FLIS_H_ADSPMSGD      0x20U

#define FLIS_AEE_SUCCESS     0
#define FLIS_AEE_EFILE       ((int32_t)0x80000402U)
#define FLIS_AEE_EBADPARM    ((int32_t)0x80000406U)
#define FLIS_AEE_ENOSUCH     ((int32_t)0x80000410U)
#define FLIS_AEE_EUNSUP      ((int32_t)0x80000414U)

typedef int  (*FLIS_READ_FILE_CB)(void *ctx, const char *path, uint8_t **out_buf, uint32_t *out_len);
typedef void (*FLIS_FREE_FILE_CB)(void *ctx, uint8_t *buf);
typedef int  (*FLIS_STAT_CB)(void *ctx, const char *path, int *out_is_dir, uint64_t *out_size);
typedef int  (*FLIS_LIST_DIR_CB)(void *ctx, const char *path, uint8_t **out_names, uint32_t *out_len);
typedef void (*FLIS_LOG_CB)(void *ctx, const char *op, const char *s, uint32_t a, uint32_t b);

typedef struct _FLIS_FILE {
    uint8_t  used;
    uint8_t  writable;
    uint8_t *data;
    uint32_t len;
    uint32_t pos;
} FLIS_FILE;

typedef struct _FLIS_DIR {
    uint8_t  used;
    uint8_t *names;   /* NUL-separated ASCII entry names */
    uint32_t len;
    uint32_t pos;
    uint32_t idx;
} FLIS_DIR;

typedef struct _FLIS_ARG {
    uint8_t *pv;
    uint32_t len;
} FLIS_ARG;

typedef struct _QCOM_FASTRPC_LISTENER {
    FLIS_READ_FILE_CB read_cb;
    FLIS_FREE_FILE_CB free_cb;
    FLIS_STAT_CB      stat_cb;
    FLIS_LIST_DIR_CB  list_dir_cb;
    FLIS_LOG_CB       log_cb;
    void             *cb_ctx;
    uint32_t          seq;
    uint32_t          calls;
    uint32_t          out0_off;
    FLIS_FILE         files[FLIS_MAX_FILES];
    FLIS_DIR          dirs[FLIS_MAX_DIRS];
} QCOM_FASTRPC_LISTENER;

static inline void qcom_flis_init(QCOM_FASTRPC_LISTENER *l,
                                  FLIS_READ_FILE_CB rcb, FLIS_FREE_FILE_CB fcb,
                                  FLIS_STAT_CB scb, FLIS_LIST_DIR_CB dcb,
                                  FLIS_LOG_CB lcb, void *ctx) {
    for (size_t i = 0; i < sizeof(*l); i++) ((uint8_t *)l)[i] = 0;
    l->read_cb     = rcb;
    l->free_cb     = fcb;
    l->stat_cb     = scb;
    l->list_dir_cb = dcb;
    l->log_cb      = lcb;
    l->cb_ctx      = ctx;
    l->seq         = 10U;
}

static inline void qcom_flis_shutdown(QCOM_FASTRPC_LISTENER *l) {
    for (uint32_t i = 0; i < FLIS_MAX_FILES; i++) {
        if (l->files[i].used && l->files[i].data && l->free_cb) l->free_cb(l->cb_ctx, l->files[i].data);
        l->files[i].used = 0; l->files[i].data = NULL;
    }
    for (uint32_t i = 0; i < FLIS_MAX_DIRS; i++) {
        if (l->dirs[i].used && l->dirs[i].names && l->free_cb) l->free_cb(l->cb_ctx, l->dirs[i].names);
        l->dirs[i].used = 0; l->dirs[i].names = NULL;
    }
}

static inline int qcom_flis_streq(const char *a, const char *b) {
    if (!a || !b) return 0;
    while (*a && *b) { if (*a != *b) return 0; a++; b++; }
    return (*a == 0 && *b == 0);
}

static inline uint32_t qcom_flis_r32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint64_t qcom_flis_r64(const uint8_t *p) {
    return (uint64_t)qcom_flis_r32(p) | ((uint64_t)qcom_flis_r32(p + 4) << 32);
}
static inline void qcom_flis_w32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline void qcom_flis_w64(uint8_t *p, uint64_t v) {
    qcom_flis_w32(p, (uint32_t)v); qcom_flis_w32(p + 4, (uint32_t)(v >> 32));
}

/*
 * Build adsp_listener_next2(prevCtx, prevResult, prevbufs[prevLen], &ctx, &handle, &sc, inBufs[64K], &req)
 * using non-zero page-aligned rpra[].pv offsets and 64 KiB DMA regions inside fastrpc_heap_va/pa.
 */
static inline int qcom_flis_build_next2(
    QCOM_FASTRPC_LISTENER *l, uint8_t *heap_va, uint64_t heap_pa,
    int32_t client_id, uint32_t pd,
    uint32_t prev_ctx, int32_t prev_res, uint32_t prev_len,
    QCOM_FASTRPC_MSG *out_msg)
{
    if (!l || !heap_va || !heap_pa || prev_len > FLIS_PREV_CAP || !out_msg) return -1;
    uint8_t *meta = heap_va + FLIS_META_OFF;
    for (uint32_t i = 0; i < QCOM_FASTRPC_PAGE_SIZE; i++) meta[i] = 0;

    uint32_t metalen = qcom_fastrpc_meta_size(4U);
    uint32_t off0 = qcom_fastrpc_align_up(metalen, QCOM_FASTRPC_ALIGN);
    uint32_t off2 = qcom_fastrpc_align_up(off0 + 16U, QCOM_FASTRPC_ALIGN);
    if (off2 + 16U > QCOM_FASTRPC_PAGE_SIZE) return -1;

    QCOM_FASTRPC_REMOTE_BUF *rpra = (QCOM_FASTRPC_REMOTE_BUF *)meta;
    QCOM_FASTRPC_INVOKE_BUF *list = (QCOM_FASTRPC_INVOKE_BUF *)(rpra + 4);
    QCOM_FASTRPC_PHY_PAGE   *pgs  = (QCOM_FASTRPC_PHY_PAGE *)(list + 4);

    uint64_t iova_meta = (3ULL << 32) | ((heap_pa + FLIS_META_OFF) & 0xFFFFFFFFULL);
    uint64_t iova_prev = (3ULL << 32) | ((heap_pa + FLIS_PREV_OFF) & 0xFFFFFFFFULL);
    uint64_t iova_in   = (3ULL << 32) | ((heap_pa + FLIS_IN_OFF)   & 0xFFFFFFFFULL);

    rpra[0].pv = off0;                          rpra[0].len = 16U;
    rpra[1].pv = prev_len ? FLIS_PREV_OFF : 0U; rpra[1].len = prev_len;
    rpra[2].pv = off2;                          rpra[2].len = 16U;
    rpra[3].pv = FLIS_IN_OFF;                   rpra[3].len = FLIS_IN_CAP;

    list[0].num = 1U; list[0].pgidx = 0U; pgs[0].addr = iova_meta; pgs[0].size = QCOM_FASTRPC_PAGE_SIZE;
    if (prev_len > 0U) {
        uint32_t prev_pg_sz = qcom_fastrpc_align_up(prev_len, QCOM_FASTRPC_PAGE_SIZE);
        list[1].num = 1U; list[1].pgidx = 1U; pgs[1].addr = iova_prev; pgs[1].size = prev_pg_sz;
    } else {
        list[1].num = 0U; list[1].pgidx = 1U; pgs[1].addr = 0; pgs[1].size = 0;
    }
    list[2].num = 1U; list[2].pgidx = 2U; pgs[2].addr = iova_meta; pgs[2].size = QCOM_FASTRPC_PAGE_SIZE;
    list[3].num = 1U; list[3].pgidx = 3U; pgs[3].addr = iova_in;   pgs[3].size = FLIS_IN_CAP;

    uint32_t *primIn = (uint32_t *)(meta + off0);
    primIn[0] = prev_ctx;
    primIn[1] = (uint32_t)prev_res;
    primIn[2] = prev_len;
    primIn[3] = FLIS_IN_CAP;

    l->out0_off = off2;
    l->seq++;

    out_msg->client_id = client_id;
    out_msg->tid       = client_id;
    out_msg->ctx       = ((uint64_t)l->seq << 16) | (uint64_t)(pd & 0x3U);
    out_msg->handle    = 3U; /* _const_adsp_listener_handle */
    out_msg->sc        = QCOM_FASTRPC_SCALARS(4U, 2U, 2U); /* mid=4 next2 */
    out_msg->addr      = iova_meta;
    out_msg->size      = QCOM_FASTRPC_PAGE_SIZE;
    return 0;
}

static inline int32_t qcom_flis_open_file(QCOM_FASTRPC_LISTENER *l, const char *name, const char *mode, uint32_t *out_fd) {
    uint32_t slot = FLIS_MAX_FILES;
    for (uint32_t i = 0; i < FLIS_MAX_FILES; i++) {
        if (!l->files[i].used) { slot = i; break; }
    }
    if (slot == FLIS_MAX_FILES) return FLIS_AEE_EFILE;

    int is_write = 0;
    if (mode) {
        for (const char *m = mode; *m; m++) {
            if (*m == 'w' || *m == 'a') is_write = 1;
        }
    }

    uint8_t *buf = NULL;
    uint32_t len = 0;
    int ok = (l->read_cb && l->read_cb(l->cb_ctx, name, &buf, &len) == 0);
    if (!ok && is_write) {
        l->files[slot].used = 1U;
        l->files[slot].writable = 1U;
        l->files[slot].data = NULL;
        l->files[slot].len = 0U;
        l->files[slot].pos = 0U;
        *out_fd = slot + 1U;
        if (l->log_cb) l->log_cb(l->cb_ctx, "STD_OPEN_W", name, *out_fd, 0U);
        return FLIS_AEE_SUCCESS;
    }
    if (!ok) {
        if (l->log_cb) l->log_cb(l->cb_ctx, "STD_OPEN_MISS", name, 0U, 0U);
        return FLIS_AEE_EFILE;
    }

    l->files[slot].used = 1U;
    l->files[slot].writable = (uint8_t)is_write;
    l->files[slot].data = buf;
    l->files[slot].len = len;
    l->files[slot].pos = 0U;
    *out_fd = slot + 1U;
    if (l->log_cb) l->log_cb(l->cb_ctx, "STD_OPEN_HIT", name, *out_fd, len);
    return FLIS_AEE_SUCCESS;
}

static inline int32_t qcom_flis_dispatch(
    QCOM_FASTRPC_LISTENER *l, uint8_t *heap_va,
    uint32_t handle, uint32_t sc, uint32_t in_req_len,
    uint32_t *out_prev_len)
{
    *out_prev_len = 0U;
    uint32_t mid     = (sc >> 24) & 0x1FU;
    uint32_t inbufs  = (sc >> 16) & 0xFFU;
    uint32_t outbufs = (sc >> 8)  & 0xFFU;
    if (inbufs + outbufs > FLIS_MAX_ARGS || in_req_len > FLIS_IN_CAP) {
        return FLIS_AEE_EBADPARM;
    }

    uint8_t *in_base = heap_va + FLIS_IN_OFF;
    uint32_t cur = 0;
    FLIS_ARG args[FLIS_MAX_ARGS];
    for (uint32_t i = 0; i < FLIS_MAX_ARGS; i++) { args[i].pv = NULL; args[i].len = 0; }

    /* 1. Unpack input buffers (listener_buf.h::unpack_in_bufs) */
    for (uint32_t i = 0; i < inbufs; i++) {
        if (cur + 4U > in_req_len) return FLIS_AEE_EBADPARM;
        uint32_t blen = qcom_flis_r32(in_base + cur);
        cur += 4U;
        args[i].len = blen;
        if (blen > 0U) {
            cur = (cur + 7U) & ~7U;
            if (cur + blen > in_req_len) return FLIS_AEE_EBADPARM;
            args[i].pv = in_base + cur;
            cur += blen;
        }
    }
    /* 2. Unpack output lengths (listener_buf.h::unpack_out_lens) */
    for (uint32_t j = 0; j < outbufs; j++) {
        if (cur + 4U > in_req_len) return FLIS_AEE_EBADPARM;
        args[inbufs + j].len = qcom_flis_r32(in_base + cur);
        cur += 4U;
    }
    /* 3. Reserve & zero output buffers inside prevbufs (listener_buf.h::pack_out_bufs) */
    uint8_t *out_base = heap_va + FLIS_PREV_OFF;
    uint32_t ocs = 0;
    for (uint32_t j = 0; j < outbufs; j++) {
        uint32_t blen = args[inbufs + j].len;
        if (ocs + 4U > FLIS_PREV_CAP) return FLIS_AEE_EBADPARM;
        qcom_flis_w32(out_base + ocs, blen);
        ocs += 4U;
        if (blen > 0U) {
            ocs = (ocs + 7U) & ~7U;
            if (ocs + blen > FLIS_PREV_CAP) return FLIS_AEE_EBADPARM;
            args[inbufs + j].pv = out_base + ocs;
            for (uint32_t k = 0; k < blen; k++) out_base[ocs + k] = 0;
            ocs += blen;
        }
    }
    *out_prev_len = ocs;
    l->calls++;

    /* 4. Dispatch by handle & method */
    if (handle == FLIS_H_REMOTECTL) {
        if (mid == 0U && inbufs == 2U && outbufs == 2U && args[1].pv && args[2].pv && args[2].len >= 8U) {
            const char *mod = (const char *)args[1].pv;
            uint32_t oh = 0, dlerr = 0;
            if (qcom_flis_streq(mod, "apps_std")) {
                oh = FLIS_H_APPS_STD;
            } else if (qcom_flis_streq(mod, "adspmsgd_apps")) {
                oh = FLIS_H_ADSPMSGD;
            } else {
                dlerr = (uint32_t)FLIS_AEE_ENOSUCH;
            }
            qcom_flis_w32(args[2].pv + 0, oh);
            qcom_flis_w32(args[2].pv + 4, dlerr);
            if (l->log_cb) l->log_cb(l->cb_ctx, "RCTL_OPEN", mod, oh, dlerr);
            return FLIS_AEE_SUCCESS;
        }
        if (mid == 1U && outbufs >= 1U && args[inbufs].pv && args[inbufs].len >= 4U) {
            qcom_flis_w32(args[inbufs].pv, 0U);
            return FLIS_AEE_SUCCESS;
        }
        return FLIS_AEE_EUNSUP;
    }

    if (handle == FLIS_H_ADSPMSGD) {
        return FLIS_AEE_SUCCESS;
    }

    if (handle == FLIS_H_APPS_STD) {
        switch (mid) {
        case 0U: /* apps_std_fopen(name, mode, &fd): in=3, out=1 */
            if (inbufs == 3U && outbufs == 1U && args[1].pv && args[2].pv && args[3].pv && args[3].len >= 4U) {
                uint32_t fd = 0;
                int32_t rc = qcom_flis_open_file(l, (const char *)args[1].pv, (const char *)args[2].pv, &fd);
                qcom_flis_w32(args[3].pv, fd);
                return rc;
            }
            return FLIS_AEE_EBADPARM;

        case 19U: /* apps_std_fopen_with_env(env, delim, name, mode, &fd): in=5, out=1 */
            if (inbufs == 5U && outbufs == 1U && args[3].pv && args[4].pv && args[5].pv && args[5].len >= 4U) {
                uint32_t fd = 0;
                int32_t rc = qcom_flis_open_file(l, (const char *)args[3].pv, (const char *)args[4].pv, &fd);
                qcom_flis_w32(args[5].pv, fd);
                return rc;
            }
            return FLIS_AEE_EBADPARM;

        case 2U:  /* fflush */
        case 14U: /* clearerr */
        case 17U: /* setenv */
        case 18U: /* unsetenv */
        case 23U: /* fsync */
        case 24U: /* fremove */
        case 29U: /* mkdir */
        case 30U: /* rmdir */
            return FLIS_AEE_SUCCESS;

        case 20U: /* apps_std_fgets(fd, buf, bufLen, &bEOF): in=1, out=2 */
            if (inbufs == 1U && outbufs == 2U && args[0].pv && args[0].len >= 8U && args[1].pv && args[1].len >= 4U) {
                uint32_t fd = qcom_flis_r32(args[0].pv + 0);
                uint32_t cap = qcom_flis_r32(args[0].pv + 4);
                if (fd < 1U || fd > FLIS_MAX_FILES || !l->files[fd - 1U].used) return FLIS_AEE_EFILE;
                FLIS_FILE *f = &l->files[fd - 1U];
                if (cap > args[2].len) cap = args[2].len;
                if (!f->data || f->pos >= f->len || cap == 0U) {
                    if (args[2].pv && cap > 0U) args[2].pv[0] = 0;
                    qcom_flis_w32(args[1].pv, 1U); /* bEOF = 1 */
                    return FLIS_AEE_SUCCESS;
                }
                uint32_t n = 0;
                while (f->pos < f->len && n + 1U < cap) {
                    uint8_t ch = f->data[f->pos++];
                    if (args[2].pv) args[2].pv[n] = ch;
                    n++;
                    if (ch == '\n') break;
                }
                if (args[2].pv) args[2].pv[n] = 0;
                qcom_flis_w32(args[1].pv, 0U); /* bEOF = 0 */
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 3U: /* fclose(fd) */
            if (inbufs >= 1U && args[0].pv && args[0].len >= 4U) {
                uint32_t fd = qcom_flis_r32(args[0].pv);
                if (fd >= 1U && fd <= FLIS_MAX_FILES && l->files[fd - 1U].used) {
                    if (l->files[fd - 1U].data && l->free_cb) l->free_cb(l->cb_ctx, l->files[fd - 1U].data);
                    l->files[fd - 1U].data = NULL;
                    l->files[fd - 1U].used = 0;
                }
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 4U: /* fread(fd, buf, bufLen, &bytesRead, &bEOF): in=1, out=2 */
            if (inbufs == 1U && outbufs == 2U && args[0].pv && args[0].len >= 8U && args[1].pv && args[1].len >= 8U) {
                uint32_t fd = qcom_flis_r32(args[0].pv + 0);
                uint32_t req = qcom_flis_r32(args[0].pv + 4);
                if (fd < 1U || fd > FLIS_MAX_FILES || !l->files[fd - 1U].used) return FLIS_AEE_EFILE;
                FLIS_FILE *f = &l->files[fd - 1U];
                uint32_t rem = (f->pos < f->len) ? (f->len - f->pos) : 0U;
                uint32_t n = (req < rem) ? req : rem;
                if (n > args[2].len) n = args[2].len;
                if (n > 0U && f->data && args[2].pv) {
                    for (uint32_t i = 0; i < n; i++) args[2].pv[i] = f->data[f->pos + i];
                }
                f->pos += n;
                uint32_t eof = (f->pos >= f->len && n < req) ? 1U : 0U;
                qcom_flis_w32(args[1].pv + 0, n);
                qcom_flis_w32(args[1].pv + 4, eof);
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 5U: /* fwrite(fd, buf, bufLen, &bytesWritten, &bEOF): in=2, out=1 */
            if (inbufs == 2U && outbufs == 1U && args[0].pv && args[0].len >= 8U && args[2].pv && args[2].len >= 8U) {
                uint32_t req = qcom_flis_r32(args[0].pv + 4);
                qcom_flis_w32(args[2].pv + 0, req);
                qcom_flis_w32(args[2].pv + 4, 0U);
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 8U: /* ftell(fd, &pos) */
            if (inbufs == 1U && outbufs == 1U && args[0].pv && args[1].pv && args[1].len >= 4U) {
                uint32_t fd = qcom_flis_r32(args[0].pv);
                uint32_t pos = (fd >= 1U && fd <= FLIS_MAX_FILES && l->files[fd - 1U].used) ? l->files[fd - 1U].pos : 0U;
                qcom_flis_w32(args[1].pv, pos);
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 9U: /* fseek(fd, off, whence) */
            if (inbufs == 1U && args[0].pv && args[0].len >= 12U) {
                uint32_t fd = qcom_flis_r32(args[0].pv + 0);
                int32_t off = (int32_t)qcom_flis_r32(args[0].pv + 4);
                uint32_t wh = qcom_flis_r32(args[0].pv + 8);
                if (fd < 1U || fd > FLIS_MAX_FILES || !l->files[fd - 1U].used) return FLIS_AEE_EFILE;
                FLIS_FILE *f = &l->files[fd - 1U];
                int64_t np = (wh == 0U) ? (int64_t)off : (wh == 1U) ? ((int64_t)f->pos + off) : ((int64_t)f->len + off);
                if (np < 0) np = 0;
                if (np > (int64_t)f->len) np = (int64_t)f->len;
                f->pos = (uint32_t)np;
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 10U: /* flen(fd, &len64) */
            if (inbufs == 1U && outbufs == 1U && args[0].pv && args[1].pv && args[1].len >= 8U) {
                uint32_t fd = qcom_flis_r32(args[0].pv);
                if (fd < 1U || fd > FLIS_MAX_FILES || !l->files[fd - 1U].used) return FLIS_AEE_EFILE;
                qcom_flis_w64(args[1].pv, (uint64_t)l->files[fd - 1U].len);
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 11U: /* rewind */
            if (inbufs == 1U && args[0].pv && args[0].len >= 4U) {
                uint32_t fd = qcom_flis_r32(args[0].pv);
                if (fd >= 1U && fd <= FLIS_MAX_FILES && l->files[fd - 1U].used) l->files[fd - 1U].pos = 0;
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 12U: /* feof */
        case 13U: /* ferror */
            if (outbufs >= 1U && args[inbufs].pv && args[inbufs].len >= 4U) {
                qcom_flis_w32(args[inbufs].pv, 0U);
            }
            return FLIS_AEE_SUCCESS;

        case 15U: /* print_string */
            if (inbufs >= 2U && args[1].pv && l->log_cb) {
                l->log_cb(l->cb_ctx, "DSP_PRINT", (const char *)args[1].pv, 0U, 0U);
            }
            return FLIS_AEE_SUCCESS;

        case 16U: /* getenv(name, val, valLen, &valLenReq): in=2, out=2 */
            if (inbufs == 2U && outbufs == 2U && args[1].pv && args[2].pv && args[2].len >= 4U) {
                const char *en = (const char *)args[1].pv;
                if (l->log_cb) l->log_cb(l->cb_ctx, "STD_GETENV", en, 0U, 0U);
                if (qcom_flis_streq(en, "ADSP_LIBRARY_PATH") || qcom_flis_streq(en, "DSP_LIBRARY_PATH")) {
                    static const char kPath[] = "/vendor/dsp/adsp;/vendor/etc/sensors/config;/mnt/vendor/persist/sensors/registry/registry";
                    uint32_t plen = (uint32_t)sizeof(kPath);
                    qcom_flis_w32(args[2].pv, plen);
                    if (args[3].pv && args[3].len >= plen) {
                        for (uint32_t i = 0; i < plen; i++) args[3].pv[i] = (uint8_t)kPath[i];
                    }
                    return FLIS_AEE_SUCCESS;
                }
                qcom_flis_w32(args[2].pv, 0U);
                return FLIS_AEE_ENOSUCH;
            }
            return FLIS_AEE_EBADPARM;

        case 22U: /* fileExists(path, &exists): in=2, out=1 */
            if (inbufs == 2U && outbufs == 1U && args[1].pv && args[2].pv && args[2].len >= 1U) {
                int is_dir = 0; uint64_t fsz = 0;
                int ex = (l->stat_cb && l->stat_cb(l->cb_ctx, (const char *)args[1].pv, &is_dir, &fsz) == 0);
                args[2].pv[0] = ex ? 1U : 0U;
                if (l->log_cb) l->log_cb(l->cb_ctx, "STD_EXISTS", (const char *)args[1].pv, ex ? 1U : 0U, (uint32_t)fsz);
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 26U: /* apps_std_opendir(name, &dir): in=2, out=1 (8B handle) */
            if (inbufs == 2U && outbufs == 1U && args[1].pv && args[2].pv && args[2].len >= 8U) {
                const char *dname = (const char *)args[1].pv;
                uint32_t slot = FLIS_MAX_DIRS;
                for (uint32_t i = 0; i < FLIS_MAX_DIRS; i++) {
                    if (!l->dirs[i].used) { slot = i; break; }
                }
                if (slot == FLIS_MAX_DIRS) return FLIS_AEE_EFILE;
                uint8_t *nbuf = NULL; uint32_t nlen = 0;
                if (!l->list_dir_cb || l->list_dir_cb(l->cb_ctx, dname, &nbuf, &nlen) != 0) {
                    if (l->log_cb) l->log_cb(l->cb_ctx, "STD_OPENDIR_MISS", dname, 0U, 0U);
                    return 2; /* ENOENT */
                }
                l->dirs[slot].used = 1U;
                l->dirs[slot].names = nbuf;
                l->dirs[slot].len = nlen;
                l->dirs[slot].pos = 0U;
                l->dirs[slot].idx = 0U;
                qcom_flis_w64(args[2].pv, (uint64_t)(slot + 1U));
                if (l->log_cb) l->log_cb(l->cb_ctx, "STD_OPENDIR_HIT", dname, slot + 1U, nlen);
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 27U: /* apps_std_closedir(&dir): in=1 (8B), out=0 */
            if (inbufs == 1U && args[0].pv && args[0].len >= 8U) {
                uint64_t dh = qcom_flis_r64(args[0].pv);
                if (dh >= 1ULL && dh <= FLIS_MAX_DIRS && l->dirs[dh - 1U].used) {
                    if (l->dirs[dh - 1U].names && l->free_cb) l->free_cb(l->cb_ctx, l->dirs[dh - 1U].names);
                    l->dirs[dh - 1U].names = NULL;
                    l->dirs[dh - 1U].used = 0;
                }
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 28U: /* apps_std_readdir(&dir, &dirent[260], &bEOF[4]): in=1(8B), out=1(264B) */
            if (inbufs == 1U && outbufs == 1U && args[0].pv && args[0].len >= 8U && args[1].pv && args[1].len >= 264U) {
                uint64_t dh = qcom_flis_r64(args[0].pv);
                if (dh < 1ULL || dh > FLIS_MAX_DIRS || !l->dirs[dh - 1U].used) return 22; /* EINVAL */
                FLIS_DIR *d = &l->dirs[dh - 1U];
                if (!d->names || d->pos >= d->len) {
                    qcom_flis_w32(args[1].pv + 260, 1U); /* bEOF = 1 */
                    return FLIS_AEE_SUCCESS;
                }
                d->idx++;
                qcom_flis_w32(args[1].pv + 0, d->idx); /* dirent.ino */
                uint32_t k = 0;
                while (d->pos < d->len && d->names[d->pos] != 0) {
                    if (k < 254U) args[1].pv[4U + k++] = d->names[d->pos];
                    d->pos++;
                }
                args[1].pv[4U + k] = 0;
                if (d->pos < d->len && d->names[d->pos] == 0) d->pos++;
                qcom_flis_w32(args[1].pv + 260, 0U); /* bEOF = 0 */
                return FLIS_AEE_SUCCESS;
            }
            return FLIS_AEE_EBADPARM;

        case 31U: /* Extended method table (_skel_invoke in apps_std_skel.c) */
            if (inbufs >= 1U && args[0].pv && args[0].len >= 4U) {
                uint32_t sub = qcom_flis_r32(args[0].pv);
                if (sub == 31U && inbufs == 2U && outbufs == 1U && args[1].pv && args[2].pv && args[2].len >= 96U) {
                    /* apps_std_stat(path, apps_std_STAT[96]) */
                    const char *spath = (const char *)args[1].pv;
                    int is_dir = 0; uint64_t fsz = 0;
                    if (!l->stat_cb || l->stat_cb(l->cb_ctx, spath, &is_dir, &fsz) != 0) {
                        if (l->log_cb) l->log_cb(l->cb_ctx, "STD_STAT_MISS", spath, 0U, 0U);
                        return FLIS_AEE_EFILE;
                    }
                    uint8_t *st = args[2].pv;
                    qcom_flis_w64(st + 0,  0ULL);          /* tsz */
                    qcom_flis_w64(st + 8,  1ULL);          /* dev */
                    qcom_flis_w64(st + 16, 1ULL);          /* ino */
                    qcom_flis_w32(st + 24, is_dir ? 0x41EDU : 0x81A4U); /* S_IFDIR|0755 or S_IFREG|0644 */
                    qcom_flis_w32(st + 28, 1U);            /* nlink */
                    qcom_flis_w64(st + 32, 0ULL);          /* rdev */
                    qcom_flis_w64(st + 40, fsz);           /* size */
                    qcom_flis_w64(st + 48, 1700000000ULL); /* atime */
                    qcom_flis_w64(st + 64, 1700000000ULL); /* mtime */
                    qcom_flis_w64(st + 80, 1700000000ULL); /* ctime */
                    if (l->log_cb) l->log_cb(l->cb_ctx, "STD_STAT_HIT", spath, is_dir ? 1U : 0U, (uint32_t)fsz);
                    return FLIS_AEE_SUCCESS;
                }
                if (sub == 32U || sub == 33U) return FLIS_AEE_SUCCESS; /* ftrunc / frename */
                if (l->log_cb) l->log_cb(l->cb_ctx, "STD_EXT_UNSUP", "", sub, sc);
                return FLIS_AEE_EUNSUP;
            }
            return FLIS_AEE_EBADPARM;

        default:
            if (l->log_cb) l->log_cb(l->cb_ctx, "STD_UNSUP", "", mid, sc);
            return FLIS_AEE_EUNSUP;
        }
    }

    if (l->log_cb) l->log_cb(l->cb_ctx, "RPC_UNSUP", "", handle, sc);
    return FLIS_AEE_EUNSUP;
}

#endif /* QCOM_FASTRPC_LISTENER_H */
