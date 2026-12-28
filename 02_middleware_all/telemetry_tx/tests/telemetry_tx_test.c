/******************************************************************************
 * Copyright (c) 2026 telemetry_tx contributors
 * @file telemetry_tx_test.c
 * @brief 主机环境的遥测发送替身测试。
 * @author telemetry_tx contributors
 * @date 2026-12-21
 * @version 0.1.0
 *
 * @par 验证范围
 * 替身通过持有帧指针模拟异步读取，通过手动回报结果模拟发送结束。
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "telemetry_tx.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* ============================ 测试上下文 ============================ */

enum {
    TEST_CHANNEL_COUNT = 2
};

typedef struct {
    telemetry_tx_t telemetry;
    float pendingValues[TEST_CHANNEL_COUNT];
    float workingValues[TEST_CHANNEL_COUNT];
    uint8_t frame[TEST_CHANNEL_COUNT];
    const uint8_t *activeFrame;
    unsigned int startCount;
    bool isLocked;
    bool rejectStart;
    bool failEncode;
    bool completeDuringStart;
    const float *publishDuringStart;
} telemetry_tx_fixture_t;

/* ============================ 临界区与传输替身 ====================== */

static uintptr_t test_enter_critical(void *userContext)
{
    telemetry_tx_fixture_t *fixture = userContext;

    assert(!fixture->isLocked);
    fixture->isLocked = true;
    return 1U;
}

static void test_exit_critical(void *userContext, uintptr_t previousState)
{
    telemetry_tx_fixture_t *fixture = userContext;

    assert(fixture->isLocked);
    assert(previousState == 1U);
    fixture->isLocked = false;
}

static size_t test_encode(void *userContext, const float *values, size_t channelCount,
                          uint8_t *frame, size_t frameCapacity)
{
    const telemetry_tx_fixture_t *fixture = userContext;

    assert(!fixture->isLocked);
    assert(fixture->activeFrame == NULL);
    assert(channelCount == TEST_CHANNEL_COUNT);
    assert(frameCapacity == TEST_CHANNEL_COUNT);
    if (fixture->failEncode) {
        return 0U;
    }

    for (size_t index = 0; index < channelCount; index++) {
        frame[index] = (uint8_t)values[index];
    }
    return channelCount;
}

static bool test_start(void *userContext, const uint8_t *frame, size_t frameLength)
{
    telemetry_tx_fixture_t *fixture = userContext;

    assert(!fixture->isLocked);
    assert(fixture->activeFrame == NULL);
    assert(frame == fixture->frame);
    assert(frameLength == sizeof(fixture->frame));
    fixture->startCount++;

    if (fixture->publishDuringStart != NULL) {
        telemetry_tx_publish(&fixture->telemetry, fixture->publishDuringStart);
    }
    if (fixture->rejectStart) {
        return false;
    }
    if (fixture->completeDuringStart) {
        telemetry_tx_on_tx_result(&fixture->telemetry, true);
    } else {
        fixture->activeFrame = frame;
    }
    return true;
}

/* ============================ 测试准备与完成事件 ==================== */

static void test_init(telemetry_tx_fixture_t *fixture)
{
    const telemetry_tx_config_t config = {
        .userContext = fixture,
        .encode = test_encode,
        .start = test_start,
        .enterCritical = test_enter_critical,
        .exitCritical = test_exit_critical,
        .pendingValues = fixture->pendingValues,
        .workingValues = fixture->workingValues,
        .channelCount = TEST_CHANNEL_COUNT,
        .frame = fixture->frame,
        .frameCapacity = sizeof(fixture->frame)
    };

    assert(telemetry_tx_init(&fixture->telemetry, &config));
}

static void test_finish(telemetry_tx_fixture_t *fixture, bool isSuccessful)
{
    assert(fixture->activeFrame != NULL);
    fixture->activeFrame = NULL;
    telemetry_tx_on_tx_result(&fixture->telemetry, isSuccessful);
}

/* ============================ 测试用例 ============================== */

/** @brief 第一帧发送期间保留最新快照，只对被覆盖的快照计一次跳样。 */
static void test_busy_keeps_latest_snapshot(void)
{
    telemetry_tx_fixture_t fixture = {0};
    float first[] = {1, 10};
    const float second[] = {2, 20};
    const float latest[] = {3, 30};
    const uint8_t firstFrame[] = {1, 10};
    const uint8_t latestFrame[] = {3, 30};

    test_init(&fixture);
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.startCount == 0U);
    telemetry_tx_publish(&fixture.telemetry, first);
    /* 修改采样数组，验证发布后发送服务读取的是自己的快照。 */
    first[0] = 99;
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.activeFrame == fixture.frame);
    assert(memcmp(fixture.activeFrame, firstFrame, sizeof(firstFrame)) == 0);

    telemetry_tx_publish(&fixture.telemetry, second);
    telemetry_tx_process(&fixture.telemetry);
    assert(telemetry_tx_get_stats(&fixture.telemetry).skippedCount == 0U);
    telemetry_tx_publish(&fixture.telemetry, latest);
    /* 重复轮询同一个忙状态，跳样仍只由快照覆盖触发。 */
    telemetry_tx_process(&fixture.telemetry);
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.startCount == 1U);
    assert(memcmp(fixture.activeFrame, firstFrame, sizeof(firstFrame)) == 0);
    assert(telemetry_tx_get_stats(&fixture.telemetry).skippedCount == 1U);

    test_finish(&fixture, true);
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.startCount == 2U);
    assert(fixture.activeFrame == fixture.frame);
    assert(memcmp(fixture.activeFrame, latestFrame, sizeof(latestFrame)) == 0);
    test_finish(&fixture, true);
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.startCount == 2U);
    assert(telemetry_tx_get_stats(&fixture.telemetry).completedCount == 2U);
}

/** @brief 发送启动失败后重试原快照，已有更新样本时优先保留新快照。 */
static void test_rejected_start(void)
{
    telemetry_tx_fixture_t fixture = {0};
    const float first[] = {1, 10};
    const float latest[] = {2, 20};

    test_init(&fixture);
    fixture.rejectStart = true;
    telemetry_tx_publish(&fixture.telemetry, first);
    telemetry_tx_process(&fixture.telemetry);
    assert(telemetry_tx_get_stats(&fixture.telemetry).startFailureCount == 1U);
    assert(telemetry_tx_get_stats(&fixture.telemetry).skippedCount == 0U);

    fixture.rejectStart = false;
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.activeFrame != NULL && fixture.activeFrame[0] == 1U);
    test_finish(&fixture, true);

    fixture.rejectStart = true;
    /* 在启动回调内插入一次发布，模拟发送启动与采样交错。 */
    fixture.publishDuringStart = latest;
    telemetry_tx_publish(&fixture.telemetry, first);
    telemetry_tx_process(&fixture.telemetry);
    assert(telemetry_tx_get_stats(&fixture.telemetry).startFailureCount == 2U);
    assert(telemetry_tx_get_stats(&fixture.telemetry).skippedCount == 1U);

    fixture.rejectStart = false;
    fixture.publishDuringStart = NULL;
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.activeFrame != NULL && fixture.activeFrame[0] == 2U);
    test_finish(&fixture, true);
}

/** @brief 验证编码失败和传输失败后的恢复，以及启动时同步回报完成。 */
static void test_error_and_immediate_completion(void)
{
    telemetry_tx_fixture_t fixture = {0};
    const float sample[] = {1, 10};

    test_init(&fixture);
    fixture.failEncode = true;
    telemetry_tx_publish(&fixture.telemetry, sample);
    telemetry_tx_process(&fixture.telemetry);
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.startCount == 0U);
    assert(telemetry_tx_get_stats(&fixture.telemetry).encodeFailureCount == 1U);

    fixture.failEncode = false;
    telemetry_tx_publish(&fixture.telemetry, sample);
    telemetry_tx_process(&fixture.telemetry);
    test_finish(&fixture, false);
    assert(telemetry_tx_get_stats(&fixture.telemetry).transferFailureCount == 1U);
    assert(telemetry_tx_get_stats(&fixture.telemetry).completedCount == 0U);

    fixture.completeDuringStart = true;
    telemetry_tx_publish(&fixture.telemetry, sample);
    telemetry_tx_process(&fixture.telemetry);
    telemetry_tx_publish(&fixture.telemetry, sample);
    telemetry_tx_process(&fixture.telemetry);
    assert(fixture.startCount == 3U);
    assert(telemetry_tx_get_stats(&fixture.telemetry).completedCount == 2U);
}

/* ============================ 测试入口 ============================== */

int main(void)
{
    test_busy_keeps_latest_snapshot();
    test_rejected_start();
    test_error_and_immediate_completion();
    puts("PASS: 3 telemetry_tx host tests");
    return 0;
}
