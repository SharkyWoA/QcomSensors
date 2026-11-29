/*
 * Host unit test for qcom_fastrpc_listener.h (apps_remotectl + full apps_std reverse-RPC).
 * Build: clang -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -I../src test_fastrpc_listener_host.c -o /tmp/test_flis && /tmp/test_flis
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include "qcom_fastrpc_listener.h"

static int mock_read(void *ctx, const char *path, uint8_t **out_buf, uint32_t *out_len) {
    (void)ctx;
    if (strcmp(path, "/vendor/etc/sensors/config/sm8550_tsl2522_0.json") == 0 ||
        strcmp(path, "sm8550_tsl2522_0.json") == 0) {
        const char *body = "{\"tsl2522_0\":{\"slave_config\":57}}";
        uint32_t n = (uint32_t)strlen(body);
        uint8_t *b = (uint8_t *)malloc(n);
        memcpy(b, body, n);
        *out_buf = b; *out_len = n;
        return 0;
    }
    return -1;
}
static void mock_free(void *ctx, uint8_t *buf) { (void)ctx; free(buf); }
static int mock_stat(void *ctx, const char *path, int *is_dir, uint64_t *sz) {
    (void)ctx;
    if (strcmp(path, "/vendor/etc/sensors/config") == 0) { *is_dir = 1; *sz = 0; return 0; }
    if (strcmp(path, "/vendor/etc/sensors/config/sm8550_tsl2522_0.json") == 0) { *is_dir = 0; *sz = 33; return 0; }
    return -1;
}
static int mock_list_dir(void *ctx, const char *path, uint8_t **out_names, uint32_t *out_len) {
    (void)ctx;
    if (strcmp(path, "/vendor/etc/sensors/config") == 0) {
        const char entries[] = "sm8550_tsl2522_0.json\0sm8550_icm4x6xx_0.json\0";
        uint32_t n = (uint32_t)(sizeof(entries) - 1);
        uint8_t *b = (uint8_t *)malloc(n);
        memcpy(b, entries, n);
        *out_names = b; *out_len = n;
        return 0;
    }
    return -1;
}

static uint32_t pack_req(uint8_t *in_base, int n_in, const void *const *in_p, const uint32_t *in_l, int n_out, const uint32_t *out_l) {
    uint32_t c = 0;
    for (int i = 0; i < n_in; i++) {
        qcom_flis_w32(in_base + c, in_l[i]); c += 4;
        if (in_l[i]) {
            c = (c + 7U) & ~7U;
            memcpy(in_base + c, in_p[i], in_l[i]);
            c += in_l[i];
        }
    }
    for (int j = 0; j < n_out; j++) {
        qcom_flis_w32(in_base + c, out_l[j]); c += 4;
    }
    return c;
}

static void unpack_rsp(const uint8_t *out_base, uint32_t out_total, int n_out, const uint8_t **out_p, uint32_t *out_l) {
    uint32_t c = 0;
    for (int j = 0; j < n_out; j++) {
        assert(c + 4 <= out_total);
        out_l[j] = qcom_flis_r32(out_base + c); c += 4;
        if (out_l[j]) {
            c = (c + 7U) & ~7U;
            assert(c + out_l[j] <= out_total);
            out_p[j] = out_base + c;
            c += out_l[j];
        } else {
            out_p[j] = NULL;
        }
    }
    assert(c == out_total);
}

int main(void) {
    uint8_t *heap = (uint8_t *)calloc(1, 0x40000);
    QCOM_FASTRPC_LISTENER l;
    qcom_flis_init(&l, mock_read, mock_free, mock_stat, mock_list_dir, NULL, NULL);

    /* 1. apps_remotectl_open("apps_std") */
    {
        uint32_t pin[2] = { 9, 256 };
        const char *name = "apps_std";
        const void *ip[2] = { pin, name };
        uint32_t il[2] = { 8, 9 }, ol[2] = { 8, 256 };
        uint32_t rlen = pack_req(heap + FLIS_IN_OFF, 2, ip, il, 2, ol);
        assert(rlen == 41); /* matches live v101/v103 req=41! */
        uint32_t plen = 0;
        int32_t rc = qcom_flis_dispatch(&l, heap, 0, QCOM_FASTRPC_SCALARS(0, 2, 2), rlen, &plen);
        assert(rc == 0);
        const uint8_t *op[2]; uint32_t rol[2];
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 2, op, rol);
        assert(qcom_flis_r32(op[0] + 0) == FLIS_H_APPS_STD);
        assert(qcom_flis_r32(op[0] + 4) == 0);
    }

    /* 2. apps_std_stat(dir) & apps_std_stat(file) & apps_std_stat(miss) */
    {
        const char *dp = "/vendor/etc/sensors/config";
        uint32_t pin[2] = { 31, (uint32_t)strlen(dp) + 1 };
        const void *ip[2] = { pin, dp };
        uint32_t il[2] = { 8, pin[1] }, ol[1] = { 96 };
        uint32_t rlen = pack_req(heap + FLIS_IN_OFF, 2, ip, il, 1, ol);
        uint32_t plen = 0;
        int32_t rc = qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(31, 2, 1), rlen, &plen);
        assert(rc == 0);
        const uint8_t *op[1]; uint32_t rol[1];
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 1, op, rol);
        assert(qcom_flis_r32(op[0] + 24) == 0x41EDU); /* S_IFDIR */

        const char *fp = "/vendor/etc/sensors/config/sm8550_tsl2522_0.json";
        pin[1] = (uint32_t)strlen(fp) + 1; ip[1] = fp; il[1] = pin[1];
        rlen = pack_req(heap + FLIS_IN_OFF, 2, ip, il, 1, ol);
        rc = qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(31, 2, 1), rlen, &plen);
        assert(rc == 0);
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 1, op, rol);
        assert(qcom_flis_r32(op[0] + 24) == 0x81A4U); /* S_IFREG */
        assert(qcom_flis_r64(op[0] + 40) == 33ULL);

        const char *mp = "/nonexistent";
        pin[1] = (uint32_t)strlen(mp) + 1; ip[1] = mp; il[1] = pin[1];
        rlen = pack_req(heap + FLIS_IN_OFF, 2, ip, il, 1, ol);
        rc = qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(31, 2, 1), rlen, &plen);
        assert(rc == FLIS_AEE_EFILE);
    }

    /* 3. apps_std_opendir + readdir x3 (2 files + EOF) + closedir */
    {
        const char *dp = "/vendor/etc/sensors/config";
        uint32_t pin[1] = { (uint32_t)strlen(dp) + 1 };
        const void *ip[2] = { pin, dp };
        uint32_t il[2] = { 4, pin[0] }, ol[1] = { 8 };
        uint32_t rlen = pack_req(heap + FLIS_IN_OFF, 2, ip, il, 1, ol);
        uint32_t plen = 0;
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(26, 2, 1), rlen, &plen) == 0);
        const uint8_t *op[1]; uint32_t rol[1];
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 1, op, rol);
        uint64_t dh = qcom_flis_r64(op[0]);
        assert(dh == 1ULL);

        const void *rip[1] = { &dh }; uint32_t ril[1] = { 8 }, rol_req[1] = { 264 };
        rlen = pack_req(heap + FLIS_IN_OFF, 1, rip, ril, 1, rol_req);
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(28, 1, 1), rlen, &plen) == 0);
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 1, op, rol);
        assert(qcom_flis_r32(op[0] + 260) == 0);
        assert(strcmp((const char *)(op[0] + 4), "sm8550_tsl2522_0.json") == 0);

        rlen = pack_req(heap + FLIS_IN_OFF, 1, rip, ril, 1, rol_req);
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(28, 1, 1), rlen, &plen) == 0);
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 1, op, rol);
        assert(qcom_flis_r32(op[0] + 260) == 0);
        assert(strcmp((const char *)(op[0] + 4), "sm8550_icm4x6xx_0.json") == 0);

        rlen = pack_req(heap + FLIS_IN_OFF, 1, rip, ril, 1, rol_req);
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(28, 1, 1), rlen, &plen) == 0);
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 1, op, rol);
        assert(qcom_flis_r32(op[0] + 260) == 1); /* EOF */

        rlen = pack_req(heap + FLIS_IN_OFF, 1, rip, ril, 0, NULL);
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(27, 1, 0), rlen, &plen) == 0);
    }

    /* 4. apps_std_fopen + flen + fread + fclose */
    {
        const char *fp = "/vendor/etc/sensors/config/sm8550_tsl2522_0.json";
        const char *md = "r";
        uint32_t pin[2] = { (uint32_t)strlen(fp) + 1, 2 };
        const void *ip[3] = { pin, fp, md };
        uint32_t il[3] = { 8, pin[0], 2 }, ol[1] = { 4 };
        uint32_t rlen = pack_req(heap + FLIS_IN_OFF, 3, ip, il, 1, ol);
        uint32_t plen = 0;
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(0, 3, 1), rlen, &plen) == 0);
        const uint8_t *op[2]; uint32_t rol[2];
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 1, op, rol);
        uint32_t fd = qcom_flis_r32(op[0]);
        assert(fd == 1U);

        uint32_t rpin[2] = { fd, 64 };
        const void *rip[1] = { rpin }; uint32_t ril[1] = { 8 }, rols[2] = { 8, 64 };
        rlen = pack_req(heap + FLIS_IN_OFF, 1, rip, ril, 2, rols);
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(4, 1, 2), rlen, &plen) == 0);
        unpack_rsp(heap + FLIS_PREV_OFF, plen, 2, op, rol);
        assert(qcom_flis_r32(op[0] + 0) == 33U);
        assert(qcom_flis_r32(op[0] + 4) == 1U); /* EOF */
        assert(memcmp(op[1], "{\"tsl2522_0\":{\"slave_config\":57}}", 33) == 0);

        const void *cip[1] = { &fd }; uint32_t cil[1] = { 4 };
        rlen = pack_req(heap + FLIS_IN_OFF, 1, cip, cil, 0, NULL);
        assert(qcom_flis_dispatch(&l, heap, FLIS_H_APPS_STD, QCOM_FASTRPC_SCALARS(3, 1, 0), rlen, &plen) == 0);
    }

    qcom_flis_shutdown(&l);
    free(heap);
    printf("PASS: all qcom_fastrpc_listener host tests (ASan+UBSan clean)\n");
    return 0;
}
