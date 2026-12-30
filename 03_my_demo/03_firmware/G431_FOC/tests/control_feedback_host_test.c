/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file control_feedback_host_test.c
 * @brief 验证编码器时间戳、反馈丢失、恢复和 PWM 提交结果。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "board_config.h"
#include "platform_encoder.h"
#include "platform_pwm.h"
#include "platform_time.h"
#include "service_encoder.h"
#include "service_motor.h"

static uint16_t g_encoderWord;
static uint32_t g_encoderCycles;
static uint32_t g_nowCycles;
static bool g_badParity;
static uint32_t g_stageCalls;
static bool g_expectAlignDuty;
static bool g_expectSweptDuty;
static bool g_checkDuty = true;
static platform_pwm_commit_result_t g_commitResult = PLATFORM_PWM_COMMIT_OK;

static platform_spi_result_t test_spi(uint16_t tx, uint16_t *rx, uint32_t *cycles, uint32_t deadline)
{
    (void)deadline;
    *cycles = g_encoderCycles + 40U;
    switch (tx) {
        case 0x8300U:
            *rx = g_encoderWord >> 8U;
            return PLATFORM_SPI_OK;
        case 0x8400U:
            *rx = (g_encoderWord & 255U) ^ (g_badParity ? 1U : 0U);
            *cycles = g_encoderCycles;
            return PLATFORM_SPI_OK;
        case 0x8500U:
            *rx = 0U;
            return PLATFORM_SPI_OK;
        default:
            return PLATFORM_SPI_RX_TIMEOUT;
    }
}

static const uint16_t g_readCommands[] = {0x8300U, 0x8400U, 0x8300U, 0x8400U, 0x8300U, 0x8500U};
static uint8_t g_readBytes[6];
static unsigned int g_reads;
static unsigned int g_failRead;
static platform_spi_result_t g_spiFailure;
static uint32_t g_readCycles;

static platform_spi_result_t scripted_spi(uint16_t tx, uint16_t *rx, uint32_t *cycles, uint32_t deadline)
{
    assert(g_reads < 6U);
    assert(tx == g_readCommands[g_reads] || (g_reads == 3U && tx == 0x8500U));
    const int32_t remaining = (int32_t)(deadline - g_nowCycles);
    if (remaining <= 0 || (uint32_t)remaining <= g_readCycles) {
        if (remaining > 0) g_nowCycles += (uint32_t)remaining;
        ++g_reads;
        return PLATFORM_SPI_DEADLINE;
    }
    *cycles = g_nowCycles + g_readCycles / 2U;
    g_nowCycles += g_readCycles;
    if (++g_reads == g_failRead) return g_spiFailure;
    *rx = tx == 0x8500U ? 0x5aU : g_readBytes[g_reads - 1U];
    return PLATFORM_SPI_OK;
}

static platform_spi_done_t g_done;
static platform_spi_result_t g_pendingResult;
static uint16_t g_pendingRx;
static uint32_t g_pendingCycles;

static void queue_spi(uint16_t tx, uint32_t deadline, platform_spi_done_t done,
                      platform_spi_result_t (*transfer)(uint16_t, uint16_t *, uint32_t *, uint32_t))
{
    assert(g_done == NULL);
    g_pendingResult = transfer(tx, &g_pendingRx, &g_pendingCycles, deadline);
    g_done = done;
}

static void start_scripted(uint16_t tx, uint32_t deadline, platform_spi_done_t done)
{
    queue_spi(tx, deadline, done, scripted_spi);
}

static void start_test_spi(uint16_t tx, uint32_t deadline, platform_spi_done_t done)
{
    queue_spi(tx, deadline, done, test_spi);
}

static void complete_spi(void)
{
    while (g_done != NULL) {
        const platform_spi_done_t done = g_done;
        g_done = NULL;
        done(g_pendingResult, g_pendingRx, g_pendingCycles);
    }
}

static bool read_sample(uint16_t *angle, uint8_t *status, uint32_t *cycles)
{
    assert(platform_encoder_start());
    assert(!platform_encoder_start());
    assert(platform_encoder_take(angle, status, cycles) == PLATFORM_ENCODER_PENDING);
    complete_spi();
    assert(!platform_encoder_start());
    const platform_encoder_result_t result = platform_encoder_take(angle, status, cycles);
    assert(result != PLATFORM_ENCODER_PENDING);
    assert(platform_encoder_take(angle, status, cycles) == PLATFORM_ENCODER_PENDING);
    return result == PLATFORM_ENCODER_VALID;
}

static void verify_encoder_spi(void)
{
    const uint16_t pairs[][2] = {{11199U,11200U},{11200U,11199U},{16383U,0U},{0U,16383U}};
    platform_encoder_init(start_scripted);
    g_nowCycles = UINT32_MAX - 3000U;
    g_readCycles = 1360U;
    for (unsigned int i = 0U; i < 4U; ++i) {
        const uint16_t after = pairs[i][1];
        uint16_t word = after << 2U;
        for (uint16_t bits = word; bits; bits >>= 1U) word ^= bits & 1U;
        g_readBytes[0] = pairs[i][0] >> 6U;
        g_readBytes[1] = 0xffU;
        g_readBytes[2] = g_readBytes[4] = after >> 6U;
        g_readBytes[3] = (uint8_t)word;
        g_reads = 0U;
        uint16_t angle;
        uint8_t status;
        uint32_t cycles;
        const uint32_t start = g_nowCycles;
        assert(read_sample(&angle, &status, &cycles));
        assert(angle == after && status == 0x5aU && g_reads == 6U);
        assert(cycles == start + 7U + 3U * g_readCycles + g_readCycles / 2U);
        assert(platform_encoder_last_read_diag().elapsedCycles == 11U + 6U * g_readCycles);
    }
    uint16_t angle = 123U;
    uint8_t status = 234U;
    uint32_t cycles = 345U;
    g_reads = 0U;
    g_readBytes[4] ^= 1U;
    assert(!read_sample(&angle, &status, &cycles) && g_reads == 5U);
    assert(platform_encoder_last_read_diag().reason == PLATFORM_ENCODER_COHERENCE_FAILURE);
    assert(angle == 123U && status == 234U && cycles == 345U);
    g_readBytes[4] ^= 1U;
    g_reads = 0U;
    g_readBytes[3] ^= 1U;
    assert(!read_sample(&angle, &status, &cycles) && g_reads == 5U);
    assert(platform_encoder_last_read_diag().reason == PLATFORM_ENCODER_PARITY_FAILURE);
    g_readBytes[3] ^= 1U;
    for (unsigned int i = 1U; i <= PLATFORM_SPI_COMPLETION_UNCERTAIN; ++i) {
        g_reads = 0U;
        g_failRead = 4U;
        g_spiFailure = (platform_spi_result_t)i;
        assert(!read_sample(&angle, &status, &cycles) && g_reads == 4U);
        const platform_encoder_read_diag_t d = platform_encoder_last_read_diag();
        assert(d.reason == (i == PLATFORM_SPI_DEADLINE ? PLATFORM_ENCODER_DEADLINE : PLATFORM_ENCODER_SPI_FAILURE) && d.spiResult == g_spiFailure && d.stage == 2U);
    }
    g_failRead = 0U;
    g_reads = 0U;
    g_readCycles = 1900U;
    assert(!read_sample(&angle, &status, &cycles) && g_reads == 6U);
    assert(platform_encoder_last_read_diag().reason == PLATFORM_ENCODER_DEADLINE);
    assert(platform_encoder_read_stats().recoveredSamples == 4U);
    assert(platform_encoder_read_stats().coherenceMismatches == 13U);
}

static service_encoder_sample_t poll_angle(uint16_t angle, uint32_t cycles)
{
    g_encoderWord = angle << 2U;
    uint16_t bits = g_encoderWord;
    uint16_t parity = 0U;
    while (bits != 0U) {
        parity ^= bits & 1U;
        bits >>= 1U;
    }
    g_encoderWord |= parity;
    g_encoderCycles = cycles;
    assert(platform_encoder_start());
    assert(!service_encoder_poll());
    complete_spi();
    assert(service_encoder_poll());
    assert(!service_encoder_poll());
    return service_encoder_get_sample();
}

uint32_t platform_time_now_cycles(void)
{
    return g_nowCycles++;
}

bool platform_pwm_is_test_running(void)
{
    return true;
}

platform_pwm_commit_result_t platform_pwm_stage_duty(float dutyA, float dutyB, float dutyC)
{
    if (g_expectSweptDuty) {
        assert(dutyA > 0.5f && dutyB > 0.5f && dutyC < 0.5f);
        assert(fabsf(dutyA - dutyB) < 1e-5f);
    } else if (g_expectAlignDuty) {
        assert(dutyA > 0.5f && dutyB < 0.5f && dutyB == dutyC);
    } else if (g_checkDuty) {
        assert(dutyA == 0.5f && dutyB == 0.5f && dutyC == 0.5f);
    }
    ++g_stageCalls;
    return g_commitResult;
}

static void expect_step(service_motor_step_state_t expected, bool committed)
{
    float motor[SERVICE_MOTOR_STATUS_CHANNELS];
    float timing[SERVICE_MOTOR_DIAGNOSTIC_CHANNELS];
    service_motor_read_status(motor);
    service_motor_read_diagnostics(timing);
    assert((int)timing[0] == (int)expected);
    assert(motor[5] == (committed ? 1.0f : 0.0f));
}

int main(void)
{
    const float radPerCount = 6.28318530718f / 16384.0f;
    const uint32_t start = UINT32_MAX - 200000U;
    const uint32_t times[] = {0U, 150000U, 360000U, 510000U, 690000U, 900000U};
    service_encoder_sample_t sample = {0};
    verify_encoder_spi();
    platform_encoder_init(start_test_spi);

    /* 六点横跨机械零位和 32 位周期计数回绕，间隔刻意不等。 */
    for (unsigned int i = 0U; i < 6U; ++i) {
        sample = poll_angle((uint16_t)((16382U + i) % 16384U), start + times[i]);
        assert(sample.valid && sample.sampleCycles == start + times[i]);
        assert(sample.speedValid == (i == 5U));
    }
    assert(fabsf(sample.speedRadS - 5.0f * radPerCount * 170000000.0f / 900000.0f) < 1e-5f);
    assert(fabsf(sample.relativeRad - 5.0f * radPerCount) < 1e-6f);
    g_badParity = true;
    sample = poll_angle(4U, start + 1070000U);
    assert(!sample.valid && !sample.speedValid && sample.raw == 3U);
    g_badParity = false;
    for (unsigned int i = 0U; i < 6U; ++i) {
        sample = poll_angle((uint16_t)((16388U - i) % 16384U),
                            start + 1240000U + i * 170000U);
        assert(sample.valid && sample.speedValid == (i == 5U));
    }
    assert(fabsf(sample.speedRadS + 1000.0f * radPerCount) < 1e-5f);
    assert(fabsf(sample.relativeRad) < 1e-6f);
    for (unsigned int i = 1U; i <= 5U; ++i) {
        sample = poll_angle(16383U, start + 2090000U + i * 170000U);
    }
    assert(sample.speedValid && sample.speedRadS == 0.0f);
    sample = poll_angle(0U, start + 4000000U);
    assert(sample.valid && !sample.speedValid);

    /* 上一拍成功后分别注入采样不完整、编码器失效、过期和迟写。 */
    const uint16_t raw[3] = {2042U, 2043U, 2043U};
    service_motor_set_bus(24.0f, true);
    assert(service_motor_set_command(1U, 250));
    g_nowCycles = 1000U;
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.0f, true, true, 900U);
    service_motor_on_sample(raw);
    expect_step(MOTOR_STEP_COMMITTED, true);
    service_motor_on_sample(NULL);
    expect_step(MOTOR_STEP_CURRENT_INVALID, false);
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.0f, false, false, 900U);
    service_motor_on_sample(raw);
    expect_step(MOTOR_STEP_ENCODER_INVALID, false);
    g_nowCycles = 1000000U;
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.0f, true, true, 900U);
    service_motor_on_sample(raw);
    expect_step(MOTOR_STEP_ENCODER_STALE, false);
    assert(g_stageCalls == 1U && service_motor_set_command(2U, -500));
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.0f, true, false, g_nowCycles);
    service_motor_on_sample(raw);
    expect_step(MOTOR_STEP_SPEED_UNAVAILABLE, false);
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.0f, true, true, g_nowCycles);
    g_commitResult = PLATFORM_PWM_COMMIT_LATE;
    service_motor_on_sample(raw);
    expect_step(MOTOR_STEP_DEADLINE_MISSED, false);
    g_commitResult = PLATFORM_PWM_COMMIT_OK;
    service_motor_on_sample(raw);
    expect_step(MOTOR_STEP_COMMITTED, true);
    float timing[SERVICE_MOTOR_DIAGNOSTIC_CHANNELS];
    service_motor_read_diagnostics(timing);
    assert(timing[3] == 1.0f && timing[4] == 4.0f && timing[6] == 2.0f);
    assert(service_motor_write_gain(0U, 725) && !service_motor_write_gain(0U, 726));
    assert(service_motor_write_gain(1U, 1382300) && !service_motor_write_gain(1U, 1382301));
    assert(service_motor_read_gain(1U) == 1382300);
    assert(service_motor_set_command(0U, 0) && service_motor_set_command(1U, 0));
    service_motor_set_powered(true);
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.0f, true, true, g_nowCycles);
    assert(service_motor_f06_feedback_ready());
    service_motor_set_bus(2.9f, false);
    assert(!service_motor_on_sample(raw));
    service_motor_set_bus(24.0f, true);
    assert(service_motor_on_sample(raw));
    const uint16_t overCurrent[3] = {2142U, 2043U, 2043U};
    assert(!service_motor_on_sample(overCurrent));
    service_motor_latch_fault(MOTOR_FAULT_NONE);
    float snapshot[SERVICE_MOTOR_FAULT_CHANNELS];
    service_motor_read_fault(snapshot);
    assert(snapshot[0] == MOTOR_FAULT_PHASE_CURRENT && snapshot[1] < -0.4f &&
           snapshot[2] == 0.0f && snapshot[3] == 0.0f &&
           snapshot[5] == MOTOR_STEP_OUTPUT_DISABLED && snapshot[6] == 1.0f);
    assert(service_motor_set_command(0U, 0));
    service_motor_latch_fault(MOTOR_FAULT_DRIVER);
    service_motor_read_fault(snapshot);
    assert(snapshot[0] == MOTOR_FAULT_PHASE_CURRENT && snapshot[5] == MOTOR_STEP_OUTPUT_DISABLED);
    assert(service_motor_set_command(1U, 0));
    service_motor_set_powered(true);
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.6f, true, true, g_nowCycles);
    assert(!service_motor_f06_feedback_ready() && !service_motor_on_sample(raw));
    service_motor_latch_fault(MOTOR_FAULT_NONE);
    service_motor_read_fault(snapshot);
    assert(snapshot[0] == MOTOR_FAULT_SPEED_LIMIT && fabsf(snapshot[4] - 0.6f) < 1e-6f);
    service_motor_set_powered(true);
    service_motor_latch_fault(MOTOR_FAULT_SAMPLE_TIMEOUT);
    service_motor_read_fault(snapshot);
    assert(snapshot[0] == MOTOR_FAULT_SAMPLE_TIMEOUT && snapshot[6] == 0.0f);
    service_motor_set_angle(1.0f, 0.0f, 0.0f, 0.0f, true, true, g_nowCycles);
    service_motor_set_vector_current(0.1f, 0.0f, 1.0f, 0.0f);
    g_expectAlignDuty = true;
    assert(service_motor_on_sample(raw));
    service_motor_set_vector_current(0.1f, 0.866025404f, 0.5f, 0.0747998f);
    g_expectSweptDuty = true;
    assert(service_motor_on_sample(raw));
    float status[SERVICE_MOTOR_STATUS_CHANNELS];
    service_motor_read_status(status);
    assert(fabsf(status[1] - 0.0747998f) < 1e-6f);
    service_motor_set_bus(2.9f, false);
    assert(!service_motor_on_sample(raw));
    g_expectSweptDuty = false;
    g_expectAlignDuty = false;
    g_checkDuty = false;
    service_motor_set_powered(true);
    service_motor_set_bus(24.0f, true);
    assert(service_motor_set_command(0U, 0) && service_motor_set_command(1U, 0));
    service_motor_set_angle(0.0f, 1.0f, 0.0f, 0.0f, true, true, g_nowCycles);
    for (int i = 0; i < 3; ++i) {
        for (int sign = -1; sign <= 1; sign += 2) {
            uint16_t samples[3] = {2042U, 2043U, 2043U};
            service_motor_set_powered(true);
            samples[i] += sign * 49;
            assert(service_motor_on_sample(samples));
            const uint32_t calls = g_stageCalls;
            samples[i] += sign;
            assert(!service_motor_on_sample(samples));
            assert(g_stageCalls == calls && service_motor_phase_peak() >= 0.4f);
            service_motor_latch_fault(MOTOR_FAULT_NONE);
            service_motor_read_fault(snapshot);
            assert(snapshot[0] == MOTOR_FAULT_PHASE_CURRENT);
            service_motor_set_powered(false);
        }
    }
    for (int level = 1250; level <= 1500; level += 250) {
        for (int phase = 0; phase < 3; ++phase) {
            for (int sign = -1; sign <= 1; sign += 2) {
                uint16_t samples[3] = {2042U, 2043U, 2043U};
                const float limit = level * 0.001f + 0.4f;
                const int threshold = (int)ceilf(limit / BOARD_CURRENT_NOMINAL_A_PER_COUNT);
                service_motor_set_powered(true);
                service_motor_set_fixed_pulse_limit((uint16_t)level, level == 1500);
                samples[phase] += sign * (threshold - 1);
                assert(service_motor_on_sample(samples));
                const uint32_t calls = g_stageCalls;
                samples[phase] += sign;
                assert(!service_motor_on_sample(samples));
                assert(g_stageCalls == calls);
                service_motor_latch_fault(MOTOR_FAULT_NONE);
                service_motor_read_fault(snapshot);
                assert(snapshot[0] == MOTOR_FAULT_PHASE_CURRENT);
                service_motor_set_powered(false);
            }
        }
    }
    puts("SPI timestamp, feedback recovery, PWM deadline and pulse overcurrent: PASS");
    return 0;
}
