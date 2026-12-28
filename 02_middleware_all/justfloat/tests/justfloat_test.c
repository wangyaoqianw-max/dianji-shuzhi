/******************************************************************************
 * Copyright (c) 2026 JustFloat component contributors
 * @file justfloat_test.c
 * @brief JustFloat 协议字节测试与 telemetry_tx 主机联调。
 * @author JustFloat component contributors
 * @date 2026-12-21
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "justfloat.h"
#include "telemetry_tx.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ============================ 发送替身 ============================== */

typedef struct {
    const uint8_t *activeFrame;
    size_t frameLength;
    size_t startCount;
    bool isLocked;
} justfloat_transport_fixture_t;

static uintptr_t test_enter_critical(void *userContext)
{
    justfloat_transport_fixture_t *transport = userContext;

    assert(!transport->isLocked);
    transport->isLocked = true;
    return 1U;
}

static void test_exit_critical(void *userContext, uintptr_t previousState)
{
    justfloat_transport_fixture_t *transport = userContext;

    assert(transport->isLocked);
    assert(previousState == 1U);
    transport->isLocked = false;
}

static bool test_start(void *userContext, const uint8_t *frame, size_t frameLength)
{
    justfloat_transport_fixture_t *transport = userContext;

    assert(!transport->isLocked);
    assert(transport->activeFrame == NULL);

    /* 只保留原始指针，读取时才能发现发送期间对同一缓冲区的改写。 */
    transport->activeFrame = frame;
    transport->frameLength = frameLength;
    transport->startCount++;
    return true;
}

/* ============================ 协议编码测试 ========================== */

static void test_single_channel(void)
{
    const float sample[] = {-0.0f};
    const uint8_t expected[] = {0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x80, 0x7F};
    uint8_t frame[sizeof(expected) + 1U];

    memset(frame, 0xA5, sizeof(frame));
    assert(justfloat_encode(NULL, sample, 1U, frame, sizeof(frame)) == sizeof(expected));
    assert(memcmp(frame, expected, sizeof(expected)) == 0);
    assert(frame[sizeof(expected)] == 0xA5U);
}

static void test_multiple_channels(void)
{
    const float sample[] = {1.0f, -2.5f};
    const uint8_t expected[] = {
        0x00, 0x00, 0x80, 0x3F,
        0x00, 0x00, 0x20, 0xC0,
        0x00, 0x00, 0x80, 0x7F
    };
    uint8_t frame[sizeof(expected)];

    assert(justfloat_encode(NULL, sample, 2U, frame, sizeof(frame)) == sizeof(frame));
    assert(memcmp(frame, expected, sizeof(expected)) == 0);
}

static void test_invalid_input_keeps_output(void)
{
    const float sample[] = {1.0f, -2.5f};
    const float sampleWithTail[] = {1.0f, INFINITY};
    uint8_t frame[12];
    uint8_t original[sizeof(frame)];

    memset(frame, 0xA5, sizeof(frame));
    memcpy(original, frame, sizeof(original));

    assert(justfloat_encode(NULL, NULL, 2U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(justfloat_encode(NULL, sample, 2U, NULL, sizeof(frame)) == 0U);

    assert(justfloat_encode(NULL, sample, 0U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(justfloat_encode(NULL, sample, 1U, frame, 0U) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(justfloat_encode(NULL, sample, 2U, frame, sizeof(frame) - 1U) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);

    assert(justfloat_encode(NULL, sample, SIZE_MAX, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);

    /* 保留值放在第二个通道，验证失败时第一个通道也没有写入。 */
    assert(justfloat_encode(NULL, sampleWithTail, 2U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
}

/* ============================ 遥测发送联调 ========================== */

static void test_telemetry_tx_keeps_frame_and_latest_sample(void)
{
    telemetry_tx_t telemetry;
    justfloat_transport_fixture_t transport = {0};
    float pendingValues[2];
    float workingValues[2];
    uint8_t frame[12];
    const telemetry_tx_config_t config = {
        .userContext = &transport,
        .encode = justfloat_encode,
        .start = test_start,
        .enterCritical = test_enter_critical,
        .exitCritical = test_exit_critical,
        .pendingValues = pendingValues,
        .workingValues = workingValues,
        .channelCount = 2U,
        .frame = frame,
        .frameCapacity = sizeof(frame)
    };
    const float first[] = {1.0f, -2.5f};
    const float waiting[] = {2.0f, -2.0f};
    const float latest[] = {3.0f, -4.0f};
    const uint8_t firstFrame[] = {
        0x00, 0x00, 0x80, 0x3F,
        0x00, 0x00, 0x20, 0xC0,
        0x00, 0x00, 0x80, 0x7F
    };
    const uint8_t latestFrame[] = {
        0x00, 0x00, 0x40, 0x40,
        0x00, 0x00, 0x80, 0xC0,
        0x00, 0x00, 0x80, 0x7F
    };

    assert(telemetry_tx_init(&telemetry, &config));
    telemetry_tx_publish(&telemetry, first);
    telemetry_tx_process(&telemetry);
    assert(transport.startCount == 1U);
    assert(transport.activeFrame == frame);
    assert(transport.frameLength == sizeof(firstFrame));
    assert(memcmp(transport.activeFrame, firstFrame, sizeof(firstFrame)) == 0);

    /* 第一帧仍被占用。首份待发数据只是暂存，被下一份覆盖时才计跳样。 */
    telemetry_tx_publish(&telemetry, waiting);
    telemetry_tx_process(&telemetry);
    assert(telemetry_tx_get_stats(&telemetry).skippedCount == 0U);
    telemetry_tx_publish(&telemetry, latest);
    telemetry_tx_process(&telemetry);
    telemetry_tx_process(&telemetry);
    assert(transport.startCount == 1U);
    assert(memcmp(transport.activeFrame, firstFrame, sizeof(firstFrame)) == 0);
    assert(telemetry_tx_get_stats(&telemetry).skippedCount == 1U);

    transport.activeFrame = NULL;
    telemetry_tx_on_tx_result(&telemetry, true);
    telemetry_tx_process(&telemetry);
    assert(transport.startCount == 2U);
    assert(transport.activeFrame == frame);
    assert(transport.frameLength == sizeof(latestFrame));
    assert(memcmp(transport.activeFrame, latestFrame, sizeof(latestFrame)) == 0);

    transport.activeFrame = NULL;
    telemetry_tx_on_tx_result(&telemetry, true);
    telemetry_tx_process(&telemetry);
    const telemetry_tx_stats_t stats = telemetry_tx_get_stats(&telemetry);

    assert(transport.startCount == 2U);
    assert(stats.completedCount == 2U);
    assert(stats.skippedCount == 1U);
    assert(stats.encodeFailureCount == 0U);
}

/* ============================ 测试入口 ============================== */

int main(void)
{
    test_single_channel();
    test_multiple_channels();
    test_invalid_input_keeps_output();
    test_telemetry_tx_keeps_frame_and_latest_sample();
    puts("PASS: 4 JustFloat host tests");
    return 0;
}
