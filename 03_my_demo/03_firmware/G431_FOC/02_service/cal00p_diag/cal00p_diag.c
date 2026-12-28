#include "cal00p_diag.h"

#include <stddef.h>

#include "main.h"
#include "platform_adc.h"

#define CAL00P_SAMPLE_PERIOD_MS 10U
#define CAL00P_VM_EVENT_DELTA_COUNTS 32U
#define CAL00P_QUERY_HEADER_COUNT 32U

typedef struct {
    uint32_t tick;
    uint16_t bus;
    uint16_t phase[3];
    uint16_t state;
} cal00p_sample_t;

typedef struct {
    uint32_t tick;
    uint32_t cycles;
    uint32_t pins;
    uint32_t bdtr;
    uint16_t type;
    uint16_t value;
    uint16_t state;
} cal00p_event_t;

static cal00p_sample_t g_samples[CAL00P_DIAG_SAMPLE_CAPACITY];
static cal00p_event_t g_events[CAL00P_DIAG_EVENT_CAPACITY];
static volatile uint8_t g_state;
static uint8_t g_trialCode;
static uint32_t g_resetFlags;
static uint32_t g_sampleHead;
static uint16_t g_sampleCount;
static uint32_t g_sampleOverwrites;
static uint32_t g_sampleErrors;
static uint32_t g_missedPeriods;
static uint16_t g_lastIntervalMs;
static uint16_t g_maxIntervalMs;
static uint16_t g_minIntervalMs;
static uint32_t g_lastSampleMs;
static uint32_t g_firstSampleMs;
static uint16_t g_eventCount;
static uint32_t g_eventOverflow;
static uint16_t g_lastBusRaw;
static bool g_hasBusRaw;
static bool g_hasSample;

static uint16_t cal00p_state_bits(bool driverFaultLatched,
                                  bool pwmStopLatched,
                                  uint8_t busFault)
{
    uint16_t state = 0U;
    const uint32_t pins = GPIOB->IDR;
    if (pins & DRV_NSLEEP_OC_EN_Pin) state |= 1U << 0U;
    if (pins & DRV_NFAULT_Pin) state |= 1U << 1U;
    if (TIM1->BDTR & TIM_BDTR_MOE) state |= 1U << 2U;
    if (TIM1->CR1 & TIM_CR1_CEN) state |= 1U << 3U;
    if (TIM2->CR1 & TIM_CR1_CEN) state |= 1U << 4U;
    if (driverFaultLatched) state |= 1U << 5U;
    if (pwmStopLatched) state |= 1U << 6U;
    if (TIM1->CCER & (TIM_CCER_CC1E | TIM_CCER_CC1NE |
                      TIM_CCER_CC2E | TIM_CCER_CC2NE |
                      TIM_CCER_CC3E | TIM_CCER_CC3NE)) state |= 1U << 7U;
    state |= ((uint16_t)busFault & 7U) << 8U;
    return state;
}

void cal00p_diag_init(uint32_t resetFlags)
{
    g_resetFlags = resetFlags;
}

bool cal00p_diag_arm(uint8_t trialCode, uint32_t nowMs)
{
    const uint8_t phase = trialCode / 10U;
    const uint8_t repeat = trialCode % 10U;
    if (g_state != 0U || phase < 1U || phase > 6U || repeat < 1U || repeat > 3U) {
        return false;
    }

    g_trialCode = trialCode;
    g_sampleHead = 0U;
    g_sampleCount = 0U;
    g_sampleOverwrites = 0U;
    g_sampleErrors = 0U;
    g_missedPeriods = 0U;
    g_lastIntervalMs = 0U;
    g_maxIntervalMs = 0U;
    g_minIntervalMs = UINT16_MAX;
    g_lastSampleMs = nowMs;
    g_firstSampleMs = 0U;
    g_eventCount = 0U;
    g_eventOverflow = 0U;
    g_lastBusRaw = 0U;
    g_hasBusRaw = false;
    g_hasSample = false;
    g_state = 1U;
    return true;
}

bool cal00p_diag_is_active(void)
{
    return g_state != 0U;
}

bool cal00p_diag_is_sealed(void)
{
    return g_state == 2U;
}

bool cal00p_diag_seal(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_state != 1U) {
        __set_PRIMASK(primask);
        return false;
    }
    g_state = 2U;
    __set_PRIMASK(primask);
    return true;
}

bool cal00p_diag_release(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_state != 2U) {
        __set_PRIMASK(primask);
        return false;
    }
    g_state = 0U;
    __set_PRIMASK(primask);
    return true;
}

void cal00p_diag_record_event(uint16_t type, uint16_t value, uint32_t nowMs,
                              uint32_t cycles, uint32_t pins, uint32_t bdtr,
                              bool driverFaultLatched, bool pwmStopLatched,
                              uint8_t busFault)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_state != 1U) {
        __set_PRIMASK(primask);
        return;
    }
    if (g_eventCount < CAL00P_DIAG_EVENT_CAPACITY) {
        cal00p_event_t *const event = &g_events[g_eventCount++];
        event->tick = nowMs;
        event->cycles = cycles;
        event->pins = pins;
        event->bdtr = bdtr;
        event->type = type;
        event->value = value;
        event->state = cal00p_state_bits(driverFaultLatched, pwmStopLatched, busFault);
    } else {
        ++g_eventOverflow;
    }
    __set_PRIMASK(primask);
}

void cal00p_diag_mark(uint32_t nowMs, bool driverFaultLatched,
                      bool pwmStopLatched, uint8_t busFault)
{
    if (g_state != 1U) return;
    cal00p_diag_record_event(CAL00P_EVENT_MARK, 0U, nowMs, DWT->CYCCNT,
                             GPIOB->IDR, TIM1->BDTR, driverFaultLatched,
                             pwmStopLatched, busFault);
}

void cal00p_diag_poll(uint32_t nowMs, bool driverFaultLatched,
                      bool pwmStopLatched, uint8_t busFault)
{
    if (g_state != 1U) return;
    const uint32_t interval = nowMs - g_lastSampleMs;
    if (interval < CAL00P_SAMPLE_PERIOD_MS) return;
    g_lastSampleMs = nowMs;
    if (interval > CAL00P_SAMPLE_PERIOD_MS) {
        g_missedPeriods += interval / CAL00P_SAMPLE_PERIOD_MS - 1U;
    }
    const uint16_t interval16 = interval > UINT16_MAX ? UINT16_MAX : (uint16_t)interval;
    g_lastIntervalMs = interval16;
    if (interval16 > g_maxIntervalMs) g_maxIntervalMs = interval16;
    if (interval16 < g_minIntervalMs) g_minIntervalMs = interval16;

    uint16_t raw[PLATFORM_ADC_RAW_CHANNEL_COUNT];
    if (!platform_adc_read_raw(raw)) {
        ++g_sampleErrors;
        return;
    }

    const uint16_t bus = raw[5] & 0x0fffU;
    if (g_hasBusRaw) {
        const uint16_t delta = bus > g_lastBusRaw ? bus - g_lastBusRaw : g_lastBusRaw - bus;
        if (delta >= CAL00P_VM_EVENT_DELTA_COUNTS) {
            cal00p_diag_record_event(CAL00P_EVENT_VM_DELTA, bus, nowMs,
                                     DWT->CYCCNT, GPIOB->IDR, TIM1->BDTR,
                                     driverFaultLatched, pwmStopLatched, busFault);
            g_lastBusRaw = bus;
        }
    } else {
        g_lastBusRaw = bus;
        g_hasBusRaw = true;
    }

    cal00p_sample_t *const sample = &g_samples[g_sampleHead % CAL00P_DIAG_SAMPLE_CAPACITY];
    sample->tick = nowMs;
    sample->bus = bus;
    sample->phase[0] = raw[0] & 0x0fffU;
    sample->phase[1] = raw[1] & 0x0fffU;
    sample->phase[2] = raw[2] & 0x0fffU;
    sample->state = cal00p_state_bits(driverFaultLatched, pwmStopLatched, busFault);
    if (!g_hasSample) {
        g_firstSampleMs = nowMs;
        g_hasSample = true;
    }
    ++g_sampleHead;
    if (g_sampleCount < CAL00P_DIAG_SAMPLE_CAPACITY) {
        ++g_sampleCount;
    } else {
        ++g_sampleOverwrites;
    }
}

bool cal00p_diag_read(uint32_t index, int32_t *value)
{
    if (value == NULL) return false;
    if (index < CAL00P_QUERY_HEADER_COUNT) {
        switch (index) {
        case 0U: *value = 0xca00; break;
        case 1U: *value = g_state; break;
        case 2U: *value = g_trialCode; break;
        case 3U: *value = g_sampleCount; break;
        case 4U: *value = (int32_t)(g_sampleOverwrites & 0x7fffffffU); break;
        case 5U: *value = (int32_t)(g_sampleErrors & 0x7fffffffU); break;
        case 6U: *value = (int32_t)(g_missedPeriods & 0x7fffffffU); break;
        case 7U: *value = g_lastIntervalMs; break;
        case 8U: *value = g_maxIntervalMs; break;
        case 9U: *value = g_eventCount; break;
        case 10U: *value = (int32_t)(g_eventOverflow & 0x7fffffffU); break;
        case 11U: *value = (int32_t)(g_resetFlags & 0xffffU); break;
        case 12U: *value = (int32_t)(g_resetFlags >> 16U); break;
        case 13U: *value = g_sampleCount ? g_samples[(g_sampleHead - 1U) % CAL00P_DIAG_SAMPLE_CAPACITY].state : 0; break;
        case 14U: *value = CAL00P_DIAG_SAMPLE_CAPACITY; break;
        case 15U: *value = CAL00P_SAMPLE_PERIOD_MS; break;
        case 16U: *value = (int32_t)(g_firstSampleMs & 0xffffU); break;
        case 17U: *value = (int32_t)(g_firstSampleMs >> 16U); break;
        case 18U: *value = g_lastIntervalMs; break;
        case 19U: *value = g_minIntervalMs == UINT16_MAX ? 0 : g_minIntervalMs; break;
        default: *value = 0; break;
        }
        return true;
    }

    if (index >= CAL00P_DIAG_QUERY_SAMPLE_BASE &&
        index < CAL00P_DIAG_QUERY_EVENT_BASE) {
        const uint32_t offset = index - CAL00P_DIAG_QUERY_SAMPLE_BASE;
        const uint32_t logical = offset / CAL00P_DIAG_QUERY_SAMPLE_STRIDE;
        const uint32_t field = offset % CAL00P_DIAG_QUERY_SAMPLE_STRIDE;
        if (logical >= g_sampleCount) return false;
        const uint32_t physical = (g_sampleHead + CAL00P_DIAG_SAMPLE_CAPACITY -
                                   g_sampleCount + logical) % CAL00P_DIAG_SAMPLE_CAPACITY;
        const cal00p_sample_t *const sample = &g_samples[physical];
        switch (field) {
        case 0U: *value = (int32_t)(sample->tick & 0xffffU); break;
        case 1U: *value = (int32_t)(sample->tick >> 16U); break;
        case 2U: *value = sample->state; break;
        case 3U: *value = (int32_t)(((uint32_t)sample->phase[0] << 12U) | sample->bus); break;
        default: *value = (int32_t)(((uint32_t)sample->phase[2] << 12U) | sample->phase[1]); break;
        }
        return true;
    }

    if (index >= CAL00P_DIAG_QUERY_EVENT_BASE) {
        const uint32_t offset = index - CAL00P_DIAG_QUERY_EVENT_BASE;
        const uint32_t logical = offset / CAL00P_DIAG_QUERY_EVENT_STRIDE;
        const uint32_t field = offset % CAL00P_DIAG_QUERY_EVENT_STRIDE;
        if (logical >= g_eventCount) return false;
        const cal00p_event_t *const event = &g_events[logical];
        switch (field) {
        case 0U: *value = (int32_t)(event->tick & 0xffffU); break;
        case 1U: *value = (int32_t)(event->tick >> 16U); break;
        case 2U: *value = (int32_t)(event->cycles & 0xffffU); break;
        case 3U: *value = (int32_t)(event->cycles >> 16U); break;
        case 4U: *value = event->type; break;
        case 5U: *value = event->value; break;
        case 6U: *value = (int32_t)(event->pins & 0xffffU); break;
        case 7U: *value = (int32_t)(event->bdtr & 0xffffU); break;
        default: *value = event->state; break;
        }
        return true;
    }

    return false;
}
