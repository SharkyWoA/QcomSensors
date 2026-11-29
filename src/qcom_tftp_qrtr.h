/*
 * qcom_tftp_qrtr.h - Freestanding C11 Qualcomm TFTP-over-QRTR server (service 4096 / 0x1000)
 * for SM8550 ADSP sensors_pd / audio_pd remote filesystem access (tqftpserv in kernel mode).
 * Zero polling, zero hidden state, 100% host-testable.
 */
#ifndef QCOM_TFTP_QRTR_H
#define QCOM_TFTP_QRTR_H

#include <stdint.h>
#include <stddef.h>
#include "qcom_adsp/QcomQrtr.h"

#define QCOM_TFTP_SVC_ID       4096U
#define QCOM_TFTP_LISTEN_PORT0 0x2000U /* inst 0 = MPSS */
#define QCOM_TFTP_LISTEN_PORT1 0x2010U /* inst 1 = ADSP */
#define QCOM_TFTP_LISTEN_PORT2 0x2020U /* inst 2 = SLPI/SENSORS */
#define QCOM_TFTP_LISTEN_PORT3 0x2030U /* inst 3 = CDSP */
#define QCOM_TFTP_LISTEN_PORT  QCOM_TFTP_LISTEN_PORT0
#define QCOM_TFTP_PORT_MIN     0x2040U
#define QCOM_TFTP_PORT_MAX     0x2047U
#define QCOM_TFTP_MAX_SESSIONS 8U
#define QCOM_TFTP_MAX_FILE_SZ  (256U * 1024U)
#define QCOM_TFTP_MAX_BLKSIZE  512U

typedef int (*QCOM_TFTP_READ_CB)(void *ctx, const char *req_path, uint8_t **out_buf, uint32_t *out_len);
typedef void (*QCOM_TFTP_FREE_CB)(void *ctx, uint8_t *buf);
typedef void (*QCOM_TFTP_LOG_CB)(void *ctx, const char *op, const char *path, uint32_t a, uint32_t b);

typedef struct _QCOM_TFTP_SESSION {
    uint8_t   active;
    uint8_t   is_write;
    uint8_t   done;
    uint8_t   _pad;
    uint32_t  local_port;
    uint32_t  peer_node;
    uint32_t  peer_port;
    uint32_t  blksize;
    uint32_t  data_len;
    uint8_t  *data;
} QCOM_TFTP_SESSION;

typedef struct _QCOM_TFTP_SERVER {
    QcomQrtr         *qrtr;
    QCOM_TFTP_READ_CB read_cb;
    QCOM_TFTP_FREE_CB free_cb;
    QCOM_TFTP_LOG_CB  log_cb;
    void             *cb_ctx;
    uint32_t          rrq_count;
    uint32_t          wrq_count;
    uint32_t          served_count;
    uint32_t          enoent_count;
    QCOM_TFTP_SESSION sess[QCOM_TFTP_MAX_SESSIONS];
} QCOM_TFTP_SERVER;

static inline void qcom_tftp_init(QCOM_TFTP_SERVER *s, QcomQrtr *q,
                                  QCOM_TFTP_READ_CB read_cb, QCOM_TFTP_FREE_CB free_cb,
                                  QCOM_TFTP_LOG_CB log_cb, void *cb_ctx) {
    for (size_t i = 0; i < sizeof(*s); i++) ((uint8_t *)s)[i] = 0;
    s->qrtr = q;
    s->read_cb = read_cb;
    s->free_cb = free_cb;
    s->log_cb = log_cb;
    s->cb_ctx = cb_ctx;
    for (uint32_t i = 0; i < QCOM_TFTP_MAX_SESSIONS; i++) {
        s->sess[i].local_port = QCOM_TFTP_PORT_MIN + i;
    }
}

static inline void qcom_tftp_close_session(QCOM_TFTP_SERVER *s, QCOM_TFTP_SESSION *ss) {
    if (ss->data && s->free_cb) s->free_cb(s->cb_ctx, ss->data);
    ss->data = NULL;
    ss->data_len = 0;
    ss->active = 0;
    ss->done = 0;
    ss->is_write = 0;
}

static inline void qcom_tftp_shutdown(QCOM_TFTP_SERVER *s) {
    for (uint32_t i = 0; i < QCOM_TFTP_MAX_SESSIONS; i++) {
        if (s->sess[i].active) qcom_tftp_close_session(s, &s->sess[i]);
    }
}

static inline int qcom_tftp_strieq(const char *a, const char *b) {
    while (*a && *b) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
        if (ca != cb) return 0;
        a++; b++;
    }
    return (*a == 0 && *b == 0);
}

static inline uint32_t qcom_tftp_parse_u32(const char *p) {
    uint32_t v = 0;
    while (*p >= '0' && *p <= '9') {
        v = v * 10U + (uint32_t)(*p - '0');
        p++;
    }
    return v;
}

static inline uint32_t qcom_tftp_fmt_u32(char *dst, uint32_t v) {
    char tmp[16];
    uint32_t n = 0;
    if (v == 0U) { dst[0] = '0'; dst[1] = 0; return 1U; }
    while (v && n < 15U) { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    for (uint32_t i = 0; i < n; i++) dst[i] = tmp[n - 1U - i];
    dst[n] = 0;
    return n;
}

static inline void qcom_tftp_send_error(QCOM_TFTP_SERVER *s, uint32_t from_port,
                                        uint32_t dst_node, uint32_t dst_port,
                                        uint16_t code, const char *msg) {
    uint8_t pkt[96];
    pkt[0] = 0; pkt[1] = 5;
    pkt[2] = (uint8_t)(code >> 8); pkt[3] = (uint8_t)(code & 0xFFU);
    uint32_t n = 0;
    while (msg && msg[n] && n < 80U) { pkt[4U + n] = (uint8_t)msg[n]; n++; }
    pkt[4U + n] = 0;
    (void)qcom_qrtr_send_data(s->qrtr, from_port, dst_node, dst_port, pkt, 5U + n);
}

static inline void qcom_tftp_send_ack(QCOM_TFTP_SERVER *s, uint32_t from_port,
                                      uint32_t dst_node, uint32_t dst_port, uint16_t blk) {
    uint8_t pkt[4];
    pkt[0] = 0; pkt[1] = 4;
    pkt[2] = (uint8_t)(blk >> 8); pkt[3] = (uint8_t)(blk & 0xFFU);
    (void)qcom_qrtr_send_data(s->qrtr, from_port, dst_node, dst_port, pkt, 4U);
}

static inline void qcom_tftp_send_data(QCOM_TFTP_SERVER *s, QCOM_TFTP_SESSION *ss, uint16_t blk) {
    uint8_t pkt[4U + QCOM_TFTP_MAX_BLKSIZE];
    uint32_t off = (uint32_t)(blk - 1U) * ss->blksize;
    uint32_t rem = (off < ss->data_len) ? (ss->data_len - off) : 0U;
    uint32_t len = (rem > ss->blksize) ? ss->blksize : rem;
    pkt[0] = 0; pkt[1] = 3;
    pkt[2] = (uint8_t)(blk >> 8); pkt[3] = (uint8_t)(blk & 0xFFU);
    for (uint32_t i = 0; i < len; i++) pkt[4U + i] = ss->data[off + i];
    (void)qcom_qrtr_send_data(s->qrtr, ss->local_port, ss->peer_node, ss->peer_port, pkt, 4U + len);
    if (len < ss->blksize) ss->done = 1U;
}

static inline uint32_t qcom_tftp_append_kv(uint8_t *buf, uint32_t pos, uint32_t cap,
                                           const char *k, const char *v) {
    uint32_t kl = 0, vl = 0;
    while (k[kl]) kl++;
    while (v[vl]) vl++;
    if (pos + kl + 1U + vl + 1U > cap) return pos;
    for (uint32_t i = 0; i < kl; i++) buf[pos++] = (uint8_t)k[i];
    buf[pos++] = 0;
    for (uint32_t i = 0; i < vl; i++) buf[pos++] = (uint8_t)v[i];
    buf[pos++] = 0;
    return pos;
}

static inline void qcom_tftp_on_packet(QCOM_TFTP_SERVER *s, uint32_t dst_port,
                                       uint32_t src_node, uint32_t src_port,
                                       const uint8_t *data, uint32_t len) {
    if (!s || !s->qrtr || !data || len < 2U) return;
    uint16_t op = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);

    int is_listen = (dst_port == QCOM_TFTP_LISTEN_PORT0 || dst_port == QCOM_TFTP_LISTEN_PORT1 ||
                     dst_port == QCOM_TFTP_LISTEN_PORT2 || dst_port == QCOM_TFTP_LISTEN_PORT3);
    if (is_listen && (op == 1U || op == 2U)) {
        /* Parse NUL-separated strings: filename, mode, [opt, val]... */
        const char *parts[16];
        uint32_t nparts = 0;
        uint32_t pos = 2U;
        while (pos < len && nparts < 16U) {
            parts[nparts++] = (const char *)(data + pos);
            while (pos < len && data[pos] != 0) pos++;
            pos++;
        }
        const char *fname = (nparts > 0U) ? parts[0] : "";

        /* Allocate a free session slot (or evict oldest done slot) */
        QCOM_TFTP_SESSION *ss = NULL;
        for (uint32_t i = 0; i < QCOM_TFTP_MAX_SESSIONS; i++) {
            if (!s->sess[i].active) { ss = &s->sess[i]; break; }
        }
        if (!ss) {
            for (uint32_t i = 0; i < QCOM_TFTP_MAX_SESSIONS; i++) {
                if (s->sess[i].done) { qcom_tftp_close_session(s, &s->sess[i]); ss = &s->sess[i]; break; }
            }
        }
        if (!ss) {
            qcom_tftp_close_session(s, &s->sess[0]);
            ss = &s->sess[0];
        }

        if (op == 1U) {
            s->rrq_count++;
            uint8_t *fbuf = NULL;
            uint32_t flen = 0;
            int ok = (s->read_cb && s->read_cb(s->cb_ctx, fname, &fbuf, &flen) == 0);
            if (!ok) {
                s->enoent_count++;
                if (s->log_cb) s->log_cb(s->cb_ctx, "RRQ_MISS", fname, src_node, src_port);
                qcom_tftp_send_error(s, ss->local_port, src_node, src_port, 1U, "File not found");
                return;
            }
            s->served_count++;
            ss->active = 1U;
            ss->is_write = 0U;
            ss->done = 0U;
            ss->peer_node = src_node;
            ss->peer_port = src_port;
            ss->blksize = 512U;
            ss->data = fbuf;
            ss->data_len = flen;

            uint8_t oack[192];
            oack[0] = 0; oack[1] = 6;
            uint32_t opos = 2U;
            int has_oack = 0;
            for (uint32_t i = 2U; i + 1U < nparts; i += 2U) {
                const char *k = parts[i], *v = parts[i + 1U];
                if (qcom_tftp_strieq(k, "blksize")) {
                    uint32_t req = qcom_tftp_parse_u32(v);
                    if (req < 64U) req = 64U;
                    if (req > QCOM_TFTP_MAX_BLKSIZE) req = QCOM_TFTP_MAX_BLKSIZE;
                    ss->blksize = req;
                    char nb[16]; qcom_tftp_fmt_u32(nb, ss->blksize);
                    opos = qcom_tftp_append_kv(oack, opos, sizeof(oack), "blksize", nb);
                    has_oack = 1;
                } else if (qcom_tftp_strieq(k, "tsize")) {
                    char nb[16]; qcom_tftp_fmt_u32(nb, flen);
                    opos = qcom_tftp_append_kv(oack, opos, sizeof(oack), "tsize", nb);
                    has_oack = 1;
                } else if (qcom_tftp_strieq(k, "rsize")) {
                    char nb[16]; qcom_tftp_fmt_u32(nb, flen);
                    opos = qcom_tftp_append_kv(oack, opos, sizeof(oack), "rsize", nb);
                    has_oack = 1;
                } else if (qcom_tftp_strieq(k, "wsize")) {
                    opos = qcom_tftp_append_kv(oack, opos, sizeof(oack), "wsize", "1");
                    has_oack = 1;
                }
            }
            if (s->log_cb) s->log_cb(s->cb_ctx, "RRQ_HIT", fname, flen, ss->blksize);
            if (has_oack) {
                (void)qcom_qrtr_send_data(s->qrtr, ss->local_port, src_node, src_port, oack, opos);
            } else {
                qcom_tftp_send_data(s, ss, 1U);
            }
        } else {
            /* WRQ: accept writes cleanly (ADSP sensor registry writes cache back) */
            s->wrq_count++;
            ss->active = 1U;
            ss->is_write = 1U;
            ss->done = 0U;
            ss->peer_node = src_node;
            ss->peer_port = src_port;
            ss->blksize = 512U;
            ss->data = NULL;
            ss->data_len = 0;
            uint8_t oack[128];
            oack[0] = 0; oack[1] = 6;
            uint32_t opos = 2U;
            int has_oack = 0;
            for (uint32_t i = 2U; i + 1U < nparts; i += 2U) {
                if (qcom_tftp_strieq(parts[i], "blksize")) {
                    uint32_t req = qcom_tftp_parse_u32(parts[i + 1U]);
                    if (req < 64U) req = 64U;
                    if (req > QCOM_TFTP_MAX_BLKSIZE) req = QCOM_TFTP_MAX_BLKSIZE;
                    ss->blksize = req;
                    char nb[16]; qcom_tftp_fmt_u32(nb, ss->blksize);
                    opos = qcom_tftp_append_kv(oack, opos, sizeof(oack), "blksize", nb);
                    has_oack = 1;
                } else if (qcom_tftp_strieq(parts[i], "wsize")) {
                    opos = qcom_tftp_append_kv(oack, opos, sizeof(oack), "wsize", "1");
                    has_oack = 1;
                }
            }
            if (s->log_cb) s->log_cb(s->cb_ctx, "WRQ", fname, src_node, src_port);
            if (has_oack) {
                (void)qcom_qrtr_send_data(s->qrtr, ss->local_port, src_node, src_port, oack, opos);
            } else {
                qcom_tftp_send_ack(s, ss->local_port, src_node, src_port, 0U);
            }
        }
        return;
    }

    if (dst_port >= QCOM_TFTP_PORT_MIN && dst_port <= QCOM_TFTP_PORT_MAX) {
        QCOM_TFTP_SESSION *ss = &s->sess[dst_port - QCOM_TFTP_PORT_MIN];
        if (!ss->active) return;
        if (op == 4U && !ss->is_write && len >= 4U) {
            uint16_t ack_blk = (uint16_t)(((uint16_t)data[2] << 8) | data[3]);
            if (ss->done) {
                qcom_tftp_close_session(s, ss);
            } else {
                qcom_tftp_send_data(s, ss, (uint16_t)(ack_blk + 1U));
            }
        } else if (op == 3U && ss->is_write && len >= 4U) {
            uint16_t blk = (uint16_t)(((uint16_t)data[2] << 8) | data[3]);
            uint32_t dlen = len - 4U;
            qcom_tftp_send_ack(s, ss->local_port, ss->peer_node, ss->peer_port, blk);
            if (dlen < ss->blksize) qcom_tftp_close_session(s, ss);
        } else if (op == 5U) {
            qcom_tftp_close_session(s, ss);
        }
    }
}

#endif /* QCOM_TFTP_QRTR_H */
