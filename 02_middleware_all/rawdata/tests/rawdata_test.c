/******************************************************************************
 * Copyright (c) 2026 RawData component contributors
 * @file rawdata_test.c
 * @brief 验证原始字节转交与异步缓冲区交接。
 * @author RawData component contributors
 * @date 2026-12-21
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "rawdata.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* ============================ 传输替身与应用结果 ==================== */

typedef struct {
    const uint8_t *activeData;   /* 驱动仍可能读取的缓冲区。 */
    size_t activeLength;
    size_t attemptCount;
    size_t completedCount;
    size_t errorCount;
    bool reportDuringStart;
    bool isSynchronousSuccess;
} rawdata_transport_fixture_t;

static void test_report_result(rawdata_transport_fixture_t *transport, bool isSuccessful)
{
    /* 应用收到结果时，驱动必须已经结束对该缓冲区的读取。 */
    assert(transport->activeData == NULL);
    assert(transport->activeLength == 0U);

    if (isSuccessful) {
        transport->completedCount++;
    } else {
        transport->errorCount++;
    }
}

static void test_finish(rawdata_transport_fixture_t *transport, bool isSuccessful)
{
    assert(transport->activeData != NULL);
    transport->activeData = NULL;
    transport->activeLength = 0U;
    test_report_result(transport, isSuccessful);
}

static bool test_start(void *userContext, const uint8_t *data, size_t length)
{
    rawdata_transport_fixture_t *transport = userContext;

    transport->attemptCount++;
    if (transport->activeData != NULL) {
        return false;
    }

    transport->activeData = data;
    transport->activeLength = length;
    if (transport->reportDuringStart) {
        test_finish(transport, transport->isSynchronousSuccess);
    }

    return true;
}

/* ============================ 主机测试用例 ========================== */

/** @brief 验证内嵌零字节、LF 和 FF 均原样转交。 */
static void test_original_pointer_length_and_bytes(void)
{
    rawdata_transport_fixture_t transport = {0};
    uint8_t data[] = {0x12, 0x00, 0x0A, 0xFF};
    const uint8_t expected[] = {0x12, 0x00, 0x0A, 0xFF};

    assert(rawdata_send(test_start, &transport, data, sizeof(data)));
    assert(transport.attemptCount == 1U);
    assert(transport.activeData == data);
    assert(transport.activeLength == sizeof(expected));
    assert(memcmp(transport.activeData, expected, sizeof(expected)) == 0);
    assert(transport.completedCount == 0U);
    test_finish(&transport, true);
    assert(transport.completedCount == 1U);
}

/** @brief 验证非法输入在调用传输层前被拒绝。 */
static void test_invalid_inputs(void)
{
    rawdata_transport_fixture_t transport = {0};
    const uint8_t data[] = {0x00};

    assert(!rawdata_send(NULL, &transport, data, sizeof(data)));
    assert(!rawdata_send(test_start, &transport, NULL, sizeof(data)));
    assert(!rawdata_send(test_start, &transport, data, 0U));
    assert(transport.attemptCount == 0U);
    assert(transport.activeData == NULL);
    assert(transport.completedCount == 0U && transport.errorCount == 0U);
}

/** @brief 验证忙时拒绝后仍可读取首帧，完成和错误后均可再次提交。 */
static void test_busy_completion_and_error(void)
{
    rawdata_transport_fixture_t transport = {0};
    uint8_t first[] = {0x00, 0x0A, 0xFF};
    const uint8_t firstExpected[] = {0x00, 0x0A, 0xFF};
    uint8_t next[] = {0xA5, 0x5A};

    assert(rawdata_send(test_start, &transport, first, sizeof(first)));
    assert(!rawdata_send(test_start, &transport, next, sizeof(next)));
    assert(transport.attemptCount == 2U);
    assert(transport.activeData == first);
    assert(transport.activeLength == sizeof(first));
    assert(memcmp(transport.activeData, firstExpected, sizeof(firstExpected)) == 0);
    assert(transport.completedCount == 0U && transport.errorCount == 0U);

    test_finish(&transport, true);
    assert(transport.activeData == NULL && transport.completedCount == 1U);
    first[0] = 0x11U;

    assert(rawdata_send(test_start, &transport, next, sizeof(next)));
    assert(transport.activeData == next);
    assert(transport.activeLength == sizeof(next));
    test_finish(&transport, false);
    assert(transport.activeData == NULL && transport.errorCount == 1U);
    next[0] = 0x00U;

    assert(rawdata_send(test_start, &transport, next, sizeof(next)));
    assert(transport.activeData == next && transport.activeData[0] == 0x00U);
    test_finish(&transport, true);
    assert(transport.completedCount == 2U && transport.errorCount == 1U);
}

/** @brief 验证启动回调内可以回报成功或错误并立即释放缓冲。 */
static void test_synchronous_reports(void)
{
    rawdata_transport_fixture_t transport = {
        .reportDuringStart = true,
        .isSynchronousSuccess = true
    };
    uint8_t data[] = {0x00, 0x01};

    assert(rawdata_send(test_start, &transport, data, sizeof(data)));
    assert(transport.activeData == NULL && transport.activeLength == 0U);
    assert(transport.completedCount == 1U && transport.errorCount == 0U);

    data[0] = 0xFFU;
    transport.isSynchronousSuccess = false;
    assert(rawdata_send(test_start, &transport, data, sizeof(data)));
    assert(transport.activeData == NULL && transport.activeLength == 0U);
    assert(transport.completedCount == 1U && transport.errorCount == 1U);
    assert(transport.attemptCount == 2U);
}

/* ============================ 测试入口 ============================== */

int main(void)
{
    test_original_pointer_length_and_bytes();
    test_invalid_inputs();
    test_busy_completion_and_error();
    test_synchronous_reports();
    puts("PASS: 4 RawData host tests");
    return 0;
}
