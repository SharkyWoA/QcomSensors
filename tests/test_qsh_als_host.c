/*
 * test_qsh_als_host.c - Exhaustive offline host verification (Clang ASan + UBSan) for:
 *   1. QRTR v1 + QMI SNS_CLIENT_SVC (400) + QSH Protobuf SUID lookup & ALS on-change decode
 *   2. End-to-end mock ADSP sensor_pd handshake (HELLO -> servreg_locator 0x40 -> NEW_SERVER 400 ->
 *      SUID lookup -> ON_CHANGE_CONFIG 514 -> live hardware lux callbacks)
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../src/sns_als_engine.h"

typedef struct {
    uint8_t  pkts[16][512];
    uint32_t lens[16];
    uint32_t count;
    uint32_t lux_hist[8];
    uint32_t lux_count;
} MOCK_BUS;

static int mock_send(void *ctx, const uint8_t *pkt, uint32_t len) {
    MOCK_BUS *b = (MOCK_BUS *)ctx;
    assert(b->count < 16U && len <= 512U);
    memcpy(b->pkts[b->count], pkt, len);
    b->lens[b->count] = len;
    b->count++;
    return 0;
}

static void mock_lux_cb(void *ctx, uint32_t lux, uint32_t acc) {
    MOCK_BUS *b = (MOCK_BUS *)ctx;
    (void)acc;
    assert(b->lux_count < 8U);
    b->lux_hist[b->lux_count++] = lux;
}

static void test_end_to_end_adsp_als_engine(void) {
    MOCK_BUS bus;
    memset(&bus, 0, sizeof(bus));
    SNS_ALS_ENGINE eng;
    sns_als_engine_init(&eng, mock_send, &bus, mock_lux_cb, NULL, &bus);

    /* 1. Link up -> APSS sends HELLO */
    sns_als_engine_link_up(&eng);
    assert(bus.count == 1U && qsh_rd32(bus.pkts[0] + 4) == QCOM_QRTR_HELLO);

    /* 2. ADSP (node 5) replies HELLO -> APSS announces servreg_locator (0x40) */
    uint8_t ctrl[20] = {0};
    qsh_wr32(ctrl, QCOM_QRTR_HELLO);
    uint8_t pkt[256];
    size_t n = qsh_qrtr_encode(pkt, sizeof(pkt), QCOM_QRTR_HELLO, 5U, QCOM_QRTR_PORT_CTRL,
                               QCOM_QRTR_NODE_BROADCAST, QCOM_QRTR_PORT_CTRL, ctrl, sizeof(ctrl));
    sns_als_engine_rx_packet(&eng, pkt, (uint32_t)n);
    assert(eng.qrtr.hello_received == 1U && eng.qrtr.remote_node == 5U);
    /* APSS announced servreg_locator (service 0x40 on port 1) */
    assert(bus.count >= 2U && qsh_rd32(bus.pkts[1] + 4) == QCOM_QRTR_NEW_SERVER);
    assert(qsh_rd32(bus.pkts[1] + 36) == QCOM_SERVLOC_SERVICE);

    /* 3. ADSP asks APSS servreg_locator (port 1) for "tms/servreg" domains */
    uint8_t req_qmi[64] = {0};
    const char *sname = "tms/servreg";
    uint16_t slen = (uint16_t)strlen(sname);
    req_qmi[0] = QCOM_QMI_REQUEST;
    qsh_wr16(req_qmi + 1, 1U);
    qsh_wr16(req_qmi + 3, QCOM_SERVLOC_GET_DOMAIN_LIST);
    qsh_wr16(req_qmi + 5, (uint16_t)(3U + slen));
    req_qmi[7] = 0x01U; qsh_wr16(req_qmi + 8, slen);
    memcpy(req_qmi + 10, sname, slen);
    n = qsh_qrtr_encode(pkt, sizeof(pkt), QCOM_QRTR_DATA, 5U, 0x2001U, 1U, SNS_QRTR_SERVLOC_PORT,
                        req_qmi, (uint32_t)(10U + slen));
    uint32_t before = bus.count;
    sns_als_engine_rx_packet(&eng, pkt, (uint32_t)n);
    assert(eng.servloc_reqs == 1U && eng.servloc_ans == 1U && bus.count == before + 1U);
    /* Verify answer contains "msm/adsp/sensor_pd" */
    const uint8_t *ans = bus.pkts[before];
    int has_sensor_pd = 0;
    for (uint32_t i = 0; i + 18U <= bus.lens[before]; i++) {
        if (memcmp(ans + i, "msm/adsp/sensor_pd", 18U) == 0) has_sensor_pd = 1;
    }
    assert(has_sensor_pd == 1);

    /* 4. ADSP sensor_pd starts and announces NEW_SERVER for SNS_CLIENT_SVC (400) on node 5 port 0x55 */
    memset(ctrl, 0, sizeof(ctrl));
    qsh_wr32(ctrl + 0, QCOM_QRTR_NEW_SERVER);
    qsh_wr32(ctrl + 4, QMI_SNS_CLIENT_SVC_ID);
    qsh_wr32(ctrl + 8, 1U);
    qsh_wr32(ctrl + 12, 5U);
    qsh_wr32(ctrl + 16, 0x55U);
    n = qsh_qrtr_encode(pkt, sizeof(pkt), QCOM_QRTR_NEW_SERVER, 5U, QCOM_QRTR_PORT_CTRL,
                        1U, QCOM_QRTR_PORT_CTRL, ctrl, sizeof(ctrl));
    before = bus.count;
    sns_als_engine_rx_packet(&eng, pkt, (uint32_t)n);
    assert(eng.svc400_found == 1U && eng.sns_node == 5U && eng.sns_port == 0x55U);
    assert(eng.suid_sent == 1U && bus.count == before + 1U);
    assert(qsh_rd32(bus.pkts[before] + 24) == 5U && qsh_rd32(bus.pkts[before] + 28) == 0x55U);

    /* 5. ADSP returns SUID_EVENT for "ambient_light" -> engine auto-sends ON_CHANGE_CONFIG (514) */
    uint8_t suid_pay[64], cli_ev[160], qmi[256];
    qshpb_writer w; qshpb_writer_init(&w, suid_pay, sizeof(suid_pay));
    qshpb_put_bytes(&w, 1U, (const uint8_t *)"ambient_light", 13U);
    size_t ms = 0; qshpb_submsg_begin(&w, 2U, &ms);
    qshpb_put_fixed64(&w, 1U, 0xAABBCCDDEEFF0011ULL);
    qshpb_put_fixed64(&w, 2U, 0x2233445566778899ULL);
    qshpb_submsg_end(&w, ms);

    qshpb_writer cw; qshpb_writer_init(&cw, cli_ev, sizeof(cli_ev));
    size_t m1 = 0, m2 = 0;
    qshpb_submsg_begin(&cw, 1U, &m1);
    qshpb_put_fixed64(&cw, 1U, QSH_SUID_LOOKUP_LOW);
    qshpb_put_fixed64(&cw, 2U, QSH_SUID_LOOKUP_HIGH);
    qshpb_submsg_end(&cw, m1);
    qshpb_submsg_begin(&cw, 2U, &m2);
    qshpb_put_fixed32(&cw, 1U, QSH_MSGID_SUID_EVENT);
    qshpb_put_fixed64(&cw, 2U, 1000ULL);
    qshpb_put_bytes(&cw, 3U, suid_pay, w.pos);
    qshpb_submsg_end(&cw, m2);

    uint16_t t2 = (uint16_t)(2U + cw.pos);
    uint16_t ml = (uint16_t)(3U + t2);
    qmi[0] = QMI_TYPE_IND; qsh_wr16(qmi + 1, 2U); qsh_wr16(qmi + 3, QMI_SNS_CLIENT_REPORT_IND); qsh_wr16(qmi + 5, ml);
    qmi[7] = 0x02U; qsh_wr16(qmi + 8, t2); qsh_wr16(qmi + 10, (uint16_t)cw.pos);
    memcpy(qmi + 12, cli_ev, cw.pos);

    n = qsh_qrtr_encode(pkt, sizeof(pkt), QCOM_QRTR_DATA, 5U, 0x55U, 1U, SNS_QRTR_ALS_PORT, qmi, (uint32_t)(7U + ml));
    before = bus.count;
    sns_als_engine_rx_packet(&eng, pkt, (uint32_t)n);
    assert(eng.als_suid_valid == 1U && eng.als_enabled == 1U && bus.count == before + 1U);

    /* 6. ADSP pushes two live hardware ALS events (487.6f -> 488 lux, 12.2f -> 12 lux) */
    const float samples[2] = { 487.6f, 12.2f };
    for (int s = 0; s < 2; s++) {
        uint8_t pf[4]; qsh_wr32(pf, qshpb_f32_to_bits(samples[s]));
        uint8_t sp[32]; qshpb_writer sw; qshpb_writer_init(&sw, sp, sizeof(sp));
        qshpb_put_bytes(&sw, 1U, pf, 4U); qshpb_put_uint64(&sw, 2U, 3U);

        qshpb_writer_init(&cw, cli_ev, sizeof(cli_ev));
        qshpb_submsg_begin(&cw, 1U, &m1);
        qshpb_put_fixed64(&cw, 1U, eng.als_suid.low);
        qshpb_put_fixed64(&cw, 2U, eng.als_suid.high);
        qshpb_submsg_end(&cw, m1);
        qshpb_submsg_begin(&cw, 2U, &m2);
        qshpb_put_fixed32(&cw, 1U, QSH_MSGID_STD_SENSOR_EVENT);
        qshpb_put_fixed64(&cw, 2U, 2000ULL + (uint64_t)s);
        qshpb_put_bytes(&cw, 3U, sp, sw.pos);
        qshpb_submsg_end(&cw, m2);

        t2 = (uint16_t)(2U + cw.pos); ml = (uint16_t)(3U + t2);
        qmi[0] = QMI_TYPE_IND; qsh_wr16(qmi + 1, (uint16_t)(10 + s));
        qsh_wr16(qmi + 3, QMI_SNS_CLIENT_REPORT_IND); qsh_wr16(qmi + 5, ml);
        qmi[7] = 0x02U; qsh_wr16(qmi + 8, t2); qsh_wr16(qmi + 10, (uint16_t)cw.pos);
        memcpy(qmi + 12, cli_ev, cw.pos);

        n = qsh_qrtr_encode(pkt, sizeof(pkt), QCOM_QRTR_DATA, 5U, 0x55U, 1U, SNS_QRTR_ALS_PORT, qmi, (uint32_t)(7U + ml));
        sns_als_engine_rx_packet(&eng, pkt, (uint32_t)n);
    }
    assert(eng.als_events == 2U && bus.lux_count == 2U);
    assert(bus.lux_hist[0] == 488U && bus.lux_hist[1] == 12U);
}

int main(void) {
    test_end_to_end_adsp_als_engine();
    printf("sns_als_engine_host: ALL END-TO-END TESTS PASSED (HELLO + servreg_locator 0x40 + SNS 400 + SUID + ON_CHANGE + live lux)\n");
    return 0;
}
