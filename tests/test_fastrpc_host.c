#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../src/qcom_fastrpc_proto.h"

int main(void) {
    assert(sizeof(QCOM_FASTRPC_MSG) == 40);
    assert(sizeof(QCOM_FASTRPC_INVOKE_RSP) == 12);
    assert(sizeof(QCOM_FASTRPC_REMOTE_BUF) == 16);
    assert(sizeof(QCOM_FASTRPC_INVOKE_BUF) == 8);
    assert(sizeof(QCOM_FASTRPC_PHY_PAGE) == 16);

    uint8_t page[4096];
    QCOM_FASTRPC_MSG msg;
    assert(qcom_fastrpc_build_attach_sns(page, 0x90000000ULL, 1U, 100, &msg) == 0);
    assert(msg.handle == QCOM_FASTRPC_INIT_HANDLE);
    assert(msg.sc == 0x00010000U);
    assert(msg.ctx == ((1ULL << 16) | 2ULL));
    assert(msg.addr == 0x90000000ULL && msg.size == 4096ULL);

    assert(qcom_fastrpc_build_create_static(page, 0x90001000ULL, 2U, 101, "sensorspd", &msg) == 0);
    assert(msg.handle == QCOM_FASTRPC_INIT_HANDLE);
    assert(msg.sc == 0x08030000U);
    assert(msg.ctx == ((2ULL << 16) | 1ULL));

    QCOM_FASTRPC_INVOKE_RSP rsp = { ((1ULL << 16) | 2ULL), 0 };
    uint64_t ctx = 0;
    int32_t rv = -1;
    assert(qcom_fastrpc_parse_rsp((const uint8_t *)&rsp, sizeof(rsp), &ctx, &rv) == 0);
    assert(ctx == rsp.ctx && rv == 0);
    printf("test_fastrpc_host: ALL PASSED\n");
    return 0;
}
