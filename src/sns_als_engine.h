/*
 * sns_als_engine.h - Pure freestanding C11 QRTR + Service Locator (0x40) + QSH ALS Client Engine.
 * Zero dynamic allocation, zero polling, 100% host-testable under ASan + UBSan.
 */
#ifndef SNS_ALS_ENGINE_H
#define SNS_ALS_ENGINE_H

#include <stdint.h>
#include <stddef.h>
#include "qcom_adsp/QcomQrtr.h"
#include "qsh_als_proto.h"

#define SNS_QRTR_LOCAL_NODE      1U
#define SNS_QRTR_SERVLOC_PORT    1U
#define SNS_QRTR_ALS_PORT        0x4001U

typedef void (*SNS_ALS_LUX_CB)(void *ctx, uint32_t lux_u32, uint32_t accuracy);
typedef void (*SNS_ALS_LOG_CB)(void *ctx, const char *event, uint32_t a, uint32_t b);
typedef void (*SNS_ALS_STR_CB)(void *ctx, const char *event, const char *str, uint32_t a);

typedef struct _SNS_ALS_ENGINE {
    QcomQrtr       qrtr;
    uint32_t       sns_node;
    uint32_t       sns_port;
    uint16_t       txn_id;
    uint8_t        svc400_found;
    uint8_t        suid_sent;
    uint8_t        als_suid_valid;
    uint8_t        als_enabled;
    QSH_SUID       als_suid;
    uint32_t       servloc_reqs;
    uint32_t       servloc_ans;
    uint32_t       als_events;
    uint32_t       last_lux;
    uint32_t       logged_remote;
    SNS_ALS_LUX_CB on_lux;
    SNS_ALS_LOG_CB on_log;
    SNS_ALS_STR_CB on_str;
    void          *cb_ctx;
} SNS_ALS_ENGINE;

static const char *const g_SnsPdAudio[]  = { "avs/audio", "tms/servreg", NULL };
static const char *const g_SnsPdRoot[]   = { "tms/servreg", "kernel/elf_loader", "diag/diag", NULL };
static const char *const g_SnsPdChg[]    = { "tms/servreg", "charger/charger", NULL };
static const char *const g_SnsPdSensor[] = { "tms/servreg", "sns/sensors", "qsh/sensors", "sensors/registry", NULL };
static const char *const g_SnsPdGps[]    = { "gps/gps_service", NULL };
static const QcomPdDomain g_SnsPdDomains[] = {
    { "msm/adsp/audio_pd",   74U, g_SnsPdAudio },
    { "msm/adsp/root_pd",    74U, g_SnsPdRoot },
    { "msm/adsp/charger_pd", 74U, g_SnsPdChg },
    { "msm/adsp/sensor_pd",  74U, g_SnsPdSensor },
    { "msm/cdsp/root_pd",    76U, NULL },
    { "msm/modem/root_pd",  180U, g_SnsPdGps },
};

static inline void sns_als_on_servloc(void *context, QcomQrtr *q, uint32_t port,
                                      uint32_t node, uint32_t from_port,
                                      const uint8_t *data, uint32_t length) {
    SNS_ALS_ENGINE *e = (SNS_ALS_ENGINE *)context;
    uint8_t answer[448];
    e->servloc_reqs++;
    if (e->on_str) {
        QcomQmiMessage m;
        uint32_t nsz = 0;
        if (qcom_qmi_parse(data, length, &m) == 0) {
            const uint8_t *nm = qcom_qmi_tlv(&m, 0x01, &nsz);
            char sbuf[68];
            uint32_t cp = (nsz < 64U) ? nsz : 64U;
            for (uint32_t i = 0; i < cp; i++) {
                uint8_t ch = nm ? nm[i] : 0;
                sbuf[i] = (ch >= 0x20U && ch <= 0x7EU) ? (char)ch : '.';
            }
            sbuf[cp] = 0;
            e->on_str(e->cb_ctx, "SERVLOC_REQ", sbuf, m.message);
        }
    }
    uint32_t n = qcom_servloc_answer(g_SnsPdDomains,
                                     (unsigned)(sizeof(g_SnsPdDomains) / sizeof(g_SnsPdDomains[0])),
                                     data, length, answer, sizeof(answer));
    if (n > 0U && qcom_qrtr_send_data(q, port, node, from_port, answer, n) == 0) {
        e->servloc_ans++;
        if (e->on_log) e->on_log(e->cb_ctx, "SERVLOC_ANS", e->servloc_ans, n);
    }
}

static inline void sns_als_send_pb(SNS_ALS_ENGINE *e, const uint8_t *pb, uint16_t pb_len) {
    uint8_t qmi[256];
    if (!e->svc400_found || pb_len == 0U || pb_len > 220U) return;
    e->txn_id++;
    if (e->txn_id == 0U) e->txn_id = 1U;
    size_t qlen = qsh_qmi_encode_sns_req(qmi, sizeof(qmi), e->txn_id, pb, pb_len);
    if (qlen > 0U) {
        (void)qcom_qrtr_send_data(&e->qrtr, SNS_QRTR_ALS_PORT, e->sns_node, e->sns_port, qmi, (uint32_t)qlen);
    }
}

static inline void sns_als_on_client_rx(void *context, QcomQrtr *q, uint32_t port,
                                        uint32_t node, uint32_t from_port,
                                        const uint8_t *data, uint32_t length) {
    (void)q; (void)port; (void)node; (void)from_port;
    SNS_ALS_ENGINE *e = (SNS_ALS_ENGINE *)context;
    uint64_t cid = 0;
    const uint8_t *pb = NULL;
    size_t pb_len = 0;
    if (qsh_qmi_extract_ind_pb(data, length, &cid, &pb, &pb_len) != 0) {
        return; /* QMI RESP (ack) or non-indication */
    }
    QSH_EVENT_PARSED ev;
    if (qsh_pb_parse_client_event(pb, pb_len, &ev) != 0) return;

    if (ev.has_suid_resp && !e->als_suid_valid) {
        /* Match "ambient_light" */
        static const char kAls[] = "ambient_light";
        int match = 1;
        for (size_t i = 0; kAls[i]; i++) {
            if (ev.suid_data_type[i] != kAls[i]) { match = 0; break; }
        }
        if (match && ev.suid_data_type[13] == 0 && (ev.found_suid.low || ev.found_suid.high)) {
            e->als_suid = ev.found_suid;
            e->als_suid_valid = 1U;
            if (e->on_log) {
                e->on_log(e->cb_ctx, "ALS_SUID", (uint32_t)e->als_suid.low, (uint32_t)(e->als_suid.low >> 32));
            }
            /* Immediately enable hardware interrupt-driven ON_CHANGE mode (ZERO polling!) */
            uint8_t cfg[96];
            size_t clen = qsh_pb_encode_on_change_enable(cfg, sizeof(cfg), e->als_suid);
            if (clen > 0U) {
                sns_als_send_pb(e, cfg, (uint16_t)clen);
                e->als_enabled = 1U;
                if (e->on_log) e->on_log(e->cb_ctx, "ALS_ON_CHANGE_SENT", (uint32_t)clen, 0U);
            }
        }
    }

    if (ev.has_sensor_data && ev.data_count >= 1U) {
        float lf = ev.data[0];
        if (lf < 0.0f) lf = 0.0f;
        if (lf > 100000.0f) lf = 100000.0f;
        uint32_t lux = (uint32_t)(lf + 0.5f);
        e->als_events++;
        e->last_lux = lux;
        if (e->on_lux) e->on_lux(e->cb_ctx, lux, ev.accuracy);
    }
}

static inline void sns_als_engine_init(SNS_ALS_ENGINE *e, QcomQrtrSend send_fn, void *send_ctx,
                                       SNS_ALS_LUX_CB on_lux, SNS_ALS_LOG_CB on_log, void *cb_ctx) {
    for (size_t i = 0; i < sizeof(*e); i++) ((uint8_t *)e)[i] = 0;
    e->on_lux = on_lux;
    e->on_log = on_log;
    e->cb_ctx = cb_ctx;
    qcom_qrtr_init(&e->qrtr, SNS_QRTR_LOCAL_NODE, send_fn, send_ctx);
    (void)qcom_qrtr_add_service(&e->qrtr, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE,
                                SNS_QRTR_SERVLOC_PORT, sns_als_on_servloc, e);
    /* Register local client port (service=0 keeps it unannounced; only receives replies/indications) */
    (void)qcom_qrtr_add_service(&e->qrtr, 0U, 0U, SNS_QRTR_ALS_PORT, sns_als_on_client_rx, e);
}

static inline void sns_als_engine_link_up(SNS_ALS_ENGINE *e) {
    e->qrtr.hello_sent = 0;
    e->qrtr.hello_received = 0;
    e->qrtr.remote_count = 0;
    e->qrtr.remote_node = QCOM_QRTR_NODE_BROADCAST;
    e->logged_remote = 0;
    e->svc400_found = 0;
    e->suid_sent = 0;
    e->als_suid_valid = 0;
    e->als_enabled = 0;
    qcom_qrtr_start(&e->qrtr);
}

static inline void sns_als_engine_rx_packet(SNS_ALS_ENGINE *e, const uint8_t *pkt, uint32_t len) {
    if (qcom_qrtr_receive(&e->qrtr, pkt, len) != 0) return;

    while (e->logged_remote < e->qrtr.remote_count) {
        uint32_t i = e->logged_remote++;
        if (e->on_log) {
            e->on_log(e->cb_ctx, "REMOTE_SVC", e->qrtr.remote[i].service,
                      (e->qrtr.remote[i].node << 16) | (e->qrtr.remote[i].port & 0xFFFFU));
        }
    }

    /* Check if QMI SNS_CLIENT_SVC (400) has just been announced by ADSP sensor_pd! */
    if (!e->svc400_found) {
        int idx = qcom_qrtr_find_remote(&e->qrtr, QMI_SNS_CLIENT_SVC_ID);
        if (idx >= 0) {
            e->svc400_found = 1U;
            e->sns_node = e->qrtr.remote[idx].node;
            e->sns_port = e->qrtr.remote[idx].port;
            if (e->on_log) e->on_log(e->cb_ctx, "SNS_SVC400_FOUND", e->sns_node, e->sns_port);
        }
    }
    if (e->svc400_found && !e->suid_sent) {
        uint8_t req[128];
        size_t rlen = qsh_pb_encode_suid_lookup(req, sizeof(req), "ambient_light");
        if (rlen > 0U) {
            sns_als_send_pb(e, req, (uint16_t)rlen);
            e->suid_sent = 1U;
            if (e->on_log) e->on_log(e->cb_ctx, "ALS_SUID_REQ_SENT", (uint32_t)rlen, 0U);
        }
    }
}

#endif /* SNS_ALS_ENGINE_H */
