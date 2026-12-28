/******************************************************************************
 * Copyright (c) 2026 FireWater component contributors
 * @file firewater_test.c
 * @brief FireWater 字节测试及 telemetry_tx 主机联调。
 * @author FireWater component contributors
 * @date 2026-12-21
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "firewater.h"
#include "telemetry_tx.h"

#include <assert.h>
#include <float.h>
#include <locale.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ============================ 发送替身 ============================== */

typedef struct {
    const uint8_t *activeFrame;
    size_t frameLength;
    size_t startCount;
    bool isLocked;
} firewater_transport_fixture_t;

static uintptr_t test_enter_critical(void *userContext)
{
    firewater_transport_fixture_t *transport = userContext;

    assert(!transport->isLocked);
    transport->isLocked = true;
    return 1U;
}

static void test_exit_critical(void *userContext, uintptr_t previousState)
{
    firewater_transport_fixture_t *transport = userContext;

    assert(transport->isLocked);
    assert(previousState == 1U);
    transport->isLocked = false;
}

static bool test_start(void *userContext, const uint8_t *frame, size_t frameLength)
{
    firewater_transport_fixture_t *transport = userContext;

    assert(!transport->isLocked);
    assert(transport->activeFrame == NULL);

    /* 持有原帧指针，模拟异步传输在完成回报前持续读取缓冲区。 */
    transport->activeFrame = frame;
    transport->frameLength = frameLength;
    transport->startCount++;
    return true;
}

/* ============================ 文本帧与输入校验 ====================== */

static void test_frame_bytes_and_exact_capacity(void)
{
    const float single[] = {-0.0f};
    const char expectedSingle[] = "-0.000\n";
    const float multiple[] = {1.25f, -2.5f, 1.9999f, 0.0f};
    const char expectedMultiple[] = "1.250,-2.500,2.000,0.000\n";
    uint8_t frame[sizeof(expectedMultiple)];

    memset(frame, 0xA5, sizeof(frame));
    assert(firewater_encode(NULL, single, 1U, frame, sizeof(expectedSingle) - 1U) ==
           sizeof(expectedSingle) - 1U);
    assert(memcmp(frame, expectedSingle, sizeof(expectedSingle) - 1U) == 0);
    assert(frame[sizeof(expectedSingle) - 1U] == 0xA5U);

    assert(firewater_encode(NULL, multiple, 4U, frame, sizeof(frame) - 1U) == sizeof(frame) - 1U);
    assert(memcmp(frame, expectedMultiple, sizeof(expectedMultiple) - 1U) == 0);
    assert(frame[sizeof(frame) - 1U] == 0xA5U);
}

static void test_large_finite_value(void)
{
    const float sample[] = {-FLT_MAX};
    char expected[FLT_MAX_10_EXP + 8];
    uint8_t frame[sizeof(expected)];
    const int expectedLength = snprintf(expected, sizeof(expected), "%.3f\n", (double)sample[0]);

    assert(expectedLength > 0 && (size_t)expectedLength < sizeof(expected));
    assert(firewater_encode(NULL, sample, 1U, frame, (size_t)expectedLength) == (size_t)expectedLength);
    assert(memcmp(frame, expected, (size_t)expectedLength) == 0);
}

static void test_invalid_input_and_short_buffer(void)
{
    const float sample[] = {1.25f, -2.5f};
    const float sampleWithNan[] = {1.25f, NAN};
    const float sampleWithInfinity[] = {1.25f, INFINITY};
    const float sampleWithNegativeInfinity[] = {1.25f, -INFINITY};
    uint8_t frame[sizeof("1.250,-2.500\n") - 1U];
    uint8_t original[sizeof(frame)];

    memset(frame, 0xA5, sizeof(frame));
    memcpy(original, frame, sizeof(original));

    assert(firewater_encode(NULL, NULL, 2U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(firewater_encode(NULL, sample, 2U, NULL, sizeof(frame)) == 0U);
    assert(firewater_encode(NULL, sample, 0U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(firewater_encode(NULL, sample, SIZE_MAX, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(firewater_encode(NULL, sample, 1U, frame, 0U) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);

    /* 少一字节时，最短通道长度检查能通过，实际格式化长度检查须拒绝。 */
    assert(firewater_encode(NULL, sample, 2U, frame, sizeof(frame) - 1U) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(firewater_encode(NULL, sampleWithNan, 2U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(firewater_encode(NULL, sampleWithInfinity, 2U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
    assert(firewater_encode(NULL, sampleWithNegativeInfinity, 2U, frame, sizeof(frame)) == 0U);
    assert(memcmp(frame, original, sizeof(frame)) == 0);
}

static void test_comma_decimal_locale(void)
{
    const char *const candidates[] = {"de_DE.UTF-8", "German_Germany.1252", "de-DE", "fr_FR.UTF-8"};
    const float sample[] = {1.25f};
    uint8_t frame[8];

    /* 区域名称由宿主库定义，只有实际使用逗号小数点时才执行断言。 */
    for (size_t index = 0U; index < sizeof(candidates) / sizeof(candidates[0]); index++) {
        if (setlocale(LC_NUMERIC, candidates[index]) != NULL &&
            strcmp(localeconv()->decimal_point, ",") == 0) {
            memset(frame, 0xA5, sizeof(frame));
            assert(firewater_encode(NULL, sample, 1U, frame, sizeof(frame)) == 0U);
            for (size_t byteIndex = 0U; byteIndex < sizeof(frame); byteIndex++) {
                assert(frame[byteIndex] == 0xA5U);
            }
            assert(setlocale(LC_NUMERIC, "C") != NULL);
            puts("PASS: FireWater rejects a comma-decimal locale");
            return;
        }
    }

    assert(setlocale(LC_NUMERIC, "C") != NULL);
    puts("SKIP: no comma-decimal locale available");
}

/* ============================ 遥测发送联调 ========================== */

static void test_telemetry_tx_integration(void)
{
    telemetry_tx_t telemetry;
    firewater_transport_fixture_t transport = {0};
    float pendingValues[2];
    float workingValues[2];
    const char firstFrame[] = "1.250,-2.500\n";
    const char latestFrame[] = "3.125,4.250\n";
    uint8_t frame[sizeof(firstFrame) - 1U];
    const telemetry_tx_config_t config = {
        .userContext = &transport,
        .encode = firewater_encode,
        .start = test_start,
        .enterCritical = test_enter_critical,
        .exitCritical = test_exit_critical,
        .pendingValues = pendingValues,
        .workingValues = workingValues,
        .channelCount = 2U,
        .frame = frame,
        .frameCapacity = sizeof(frame)
    };
    const float first[] = {1.25f, -2.5f};
    const float waiting[] = {2.0f, -2.0f};
    const float latest[] = {3.125f, 4.25f};
    const float tooLong[] = {100.0f, -200.0f};

    assert(telemetry_tx_init(&telemetry, &config));
    telemetry_tx_publish(&telemetry, first);
    telemetry_tx_process(&telemetry);
    assert(transport.startCount == 1U);
    assert(transport.activeFrame == frame);
    assert(transport.frameLength == sizeof(firstFrame) - 1U);
    assert(memcmp(transport.activeFrame, firstFrame, sizeof(firstFrame) - 1U) == 0);

    /* 忙时首份待发样本只暂存，第二份覆盖它时才记一次跳样。 */
    telemetry_tx_publish(&telemetry, waiting);
    telemetry_tx_process(&telemetry);
    assert(telemetry_tx_get_stats(&telemetry).skippedCount == 0U);
    telemetry_tx_publish(&telemetry, latest);
    telemetry_tx_process(&telemetry);
    telemetry_tx_process(&telemetry);
    assert(transport.startCount == 1U);
    assert(memcmp(transport.activeFrame, firstFrame, sizeof(firstFrame) - 1U) == 0);
    assert(telemetry_tx_get_stats(&telemetry).skippedCount == 1U);

    transport.activeFrame = NULL;
    telemetry_tx_on_tx_result(&telemetry, true);
    telemetry_tx_process(&telemetry);
    assert(transport.startCount == 2U);
    assert(transport.activeFrame == frame);
    assert(transport.frameLength == sizeof(latestFrame) - 1U);
    assert(memcmp(transport.activeFrame, latestFrame, sizeof(latestFrame) - 1U) == 0);

    transport.activeFrame = NULL;
    telemetry_tx_on_tx_result(&telemetry, true);
    telemetry_tx_publish(&telemetry, tooLong);
    telemetry_tx_process(&telemetry);
    telemetry_tx_process(&telemetry);
    const telemetry_tx_stats_t stats = telemetry_tx_get_stats(&telemetry);

    assert(transport.startCount == 2U);
    assert(transport.activeFrame == NULL);
    assert(stats.completedCount == 2U);
    assert(stats.skippedCount == 1U);
    assert(stats.encodeFailureCount == 1U);
}

/* ============================ 测试入口 ============================== */

int main(void)
{
    assert(setlocale(LC_NUMERIC, "C") != NULL);
    test_frame_bytes_and_exact_capacity();
    test_large_finite_value();
    test_invalid_input_and_short_buffer();
    test_comma_decimal_locale();
    test_telemetry_tx_integration();
    puts("PASS: 4 FireWater host tests");
    return 0;
}
