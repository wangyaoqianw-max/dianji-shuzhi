#include "platform_encoder.h"
#include "board_config.h"
#include "platform_time.h"
#ifdef SPI_DMA_BENCH
#include "platform_pwm.h"
volatile uint32_t g_spiBenchRequest;
volatile uint32_t g_spiBenchActive;
volatile uint32_t g_spiBenchOutcome;
volatile uint32_t g_spiBenchPublished;
#endif

typedef struct {
    uint32_t firstPairCycles;
    uint32_t retryCycles;
    uint32_t statusCycles;
    uint32_t totalCycles;
} encoder_timing_t;

volatile encoder_timing_t g_encoderTimingWorst[2];
volatile encoder_timing_t g_encoderTimingFirstFailure[2];
volatile platform_encoder_read_diag_t g_encoderFirstFailure[2];
volatile uint32_t g_encoderStarted;
volatile uint32_t g_encoderPublished;
volatile uint32_t g_encoderConsumed;
volatile uint32_t g_encoderFailed;
volatile uint32_t g_encoderMaxConsumeDelay;
volatile uint32_t g_encoderMaxCallbackCycles;

#define ENCODER_BUDGET_CYCLES (PLATFORM_ENCODER_READ_BUDGET_US * (BOARD_TIMER_CLOCK_HZ / 1000000U))

static platform_spi_start16_t s_start;
static platform_encoder_read_diag_t s_diag;
static platform_encoder_read_stats_t s_stats;
static encoder_timing_t s_timing;
static volatile enum { IDLE, BUSY, READY } s_state;
static uint32_t s_lowCycles;
static uint32_t s_retryStart;
static uint32_t s_statusStart;
static uint32_t s_readyCycles;

platform_encoder_read_diag_t platform_encoder_last_read_diag(void) { return s_diag; }
platform_encoder_read_stats_t platform_encoder_read_stats(void) { return s_stats; }

void platform_encoder_init(platform_spi_start16_t start) { s_start = start; }

static void encoder_finish(uint32_t now)
{
    s_diag.elapsedCycles = now - s_diag.startCycles;
    if (s_diag.elapsedCycles > s_stats.maxElapsedCycles) s_stats.maxElapsedCycles = s_diag.elapsedCycles;
    s_timing.totalCycles = s_diag.elapsedCycles;
    const unsigned retry = s_diag.retries != 0U;
    if (s_diag.reason != PLATFORM_ENCODER_OK) {
        ++g_encoderFailed;
        if (retry && s_timing.retryCycles == 0U) s_timing.retryCycles = now - s_retryStart;
        if (g_encoderFirstFailure[retry].reason == PLATFORM_ENCODER_OK) {
            g_encoderTimingFirstFailure[retry] = s_timing;
            g_encoderFirstFailure[retry] = s_diag;
        }
    } else {
        if (retry) ++s_stats.recoveredSamples;
        if (s_timing.totalCycles > g_encoderTimingWorst[retry].totalCycles) {
            g_encoderTimingWorst[retry] = s_timing;
        }
    }
#ifdef SPI_DMA_BENCH
    if (g_spiBenchActive != 0U) {
        g_spiBenchOutcome = 1U | ((uint32_t)s_diag.reason << 8U) |
                            ((uint32_t)s_diag.spiResult << 16U) | ((uint32_t)s_diag.retries << 24U);
        g_spiBenchPublished = g_encoderPublished + 1U;
        g_spiBenchActive = 0U;
    }
#endif
    s_readyCycles = now;
    ++g_encoderPublished;
    s_state = READY;
}

static void encoder_transaction_done(platform_spi_result_t result, uint16_t rx, uint32_t midpoint)
{
    const uint32_t now = platform_time_now_cycles();
    const uint8_t value = (uint8_t)rx;
    uint16_t word;
    if (s_state != BUSY) return;
    s_diag.spiResult = result;
    if (s_diag.stage == 4U) s_timing.statusCycles = now - s_statusStart;
    if (result != PLATFORM_SPI_OK || now - s_diag.startCycles >= ENCODER_BUDGET_CYCLES) {
        s_diag.reason = result == PLATFORM_SPI_OK || result == PLATFORM_SPI_DEADLINE ?
                        PLATFORM_ENCODER_DEADLINE : PLATFORM_ENCODER_SPI_FAILURE;
        encoder_finish(now);
        return;
    }

    switch (s_diag.stage) {
    case 1U:
        s_diag.high = value;
#ifdef SPI_DMA_BENCH
        if (g_spiBenchActive == 1U) s_diag.high ^= 1U;
#endif
        s_diag.stage = 2U;
        break;
    case 2U:
        s_diag.low = value;
        s_lowCycles = midpoint;
        s_diag.stage = 3U;
        break;
    case 3U:
        s_diag.highAgain = value;
        if (s_diag.retries == 0U) s_timing.firstPairCycles = now - s_diag.startCycles;
        if (s_diag.high != value) {
            ++s_stats.coherenceMismatches;
            if (s_diag.retries != 0U) {
                s_diag.reason = PLATFORM_ENCODER_COHERENCE_FAILURE;
                encoder_finish(now);
                return;
            }
            s_diag.retries = 1U;
            s_retryStart = now;
            s_diag.high = value;
            s_diag.stage = 2U;
            break;
        }
        word = (uint16_t)((uint16_t)s_diag.high << 8U) | s_diag.low;
        for (uint32_t shift = 8U; shift != 0U; shift >>= 1U) word ^= word >> shift;
        if ((word & 1U) != 0U) {
            s_diag.reason = PLATFORM_ENCODER_PARITY_FAILURE;
            encoder_finish(now);
            return;
        }
        s_statusStart = now;
        if (s_diag.retries != 0U) s_timing.retryCycles = now - s_retryStart;
        s_diag.stage = 4U;
        break;
    case 4U:
        s_diag.status = value;
        encoder_finish(now);
        return;
    }
    const uint32_t callbackCycles = platform_time_now_cycles() - now;
    if (callbackCycles > g_encoderMaxCallbackCycles) g_encoderMaxCallbackCycles = callbackCycles;
    const uint16_t command = s_diag.stage == 2U ? 0x8400U :
                             s_diag.stage == 4U ? 0x8500U : 0x8300U;
    s_start(command, s_diag.startCycles + ENCODER_BUDGET_CYCLES, encoder_transaction_done);
}

bool platform_encoder_start(void)
{
    if (s_state != IDLE) return false;
    s_diag = (platform_encoder_read_diag_t){.startCycles = platform_time_now_cycles(), .stage = 1U};
    s_timing = (encoder_timing_t){0};
#ifdef SPI_DMA_BENCH
    const uint32_t request = g_spiBenchRequest;
    if (request != 0U) {
        g_spiBenchRequest = 0U;
        g_spiBenchOutcome = 0U;
        if (request <= 4U && platform_pwm_is_stopped()) g_spiBenchActive = request;
    }
#ifdef SPI_DMA_TIMING_BENCH
    else if ((g_encoderStarted & 1U) != 0U && platform_pwm_is_test_running()) g_spiBenchActive = 1U;
#endif
#endif
    ++g_encoderStarted;
    s_state = BUSY;
    s_start(0x8300U, s_diag.startCycles + ENCODER_BUDGET_CYCLES, encoder_transaction_done);
    return true;
}

platform_encoder_result_t platform_encoder_take(uint16_t *angle, uint8_t *status, uint32_t *sampleCycles)
{
    if (s_state != READY) return PLATFORM_ENCODER_PENDING;
    const bool valid = s_diag.reason == PLATFORM_ENCODER_OK;
    if (valid) {
        *angle = ((uint16_t)s_diag.high << 6U) | (s_diag.low >> 2U);
        *status = s_diag.status;
        *sampleCycles = s_lowCycles;
    }
    const uint32_t delay = platform_time_now_cycles() - s_readyCycles;
    if (delay > g_encoderMaxConsumeDelay) g_encoderMaxConsumeDelay = delay;
    ++g_encoderConsumed;
    s_state = IDLE;
    return valid ? PLATFORM_ENCODER_VALID : PLATFORM_ENCODER_INVALID;
}
