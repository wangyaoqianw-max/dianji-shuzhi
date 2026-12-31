#ifndef CAL00P_DIAG_H
#define CAL00P_DIAG_H

#include <stdbool.h>
#include <stdint.h>

#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
#define CAL00P_DIAG_SAMPLE_CAPACITY 16U
#else
#define CAL00P_DIAG_SAMPLE_CAPACITY 1000U
#endif
#define CAL00P_DIAG_EVENT_CAPACITY 64U
#define CAL00P_DIAG_QUERY_SAMPLE_BASE 64U
#define CAL00P_DIAG_QUERY_SAMPLE_STRIDE 5U
#define CAL00P_DIAG_QUERY_EVENT_BASE \
    (CAL00P_DIAG_QUERY_SAMPLE_BASE + \
     CAL00P_DIAG_SAMPLE_CAPACITY * CAL00P_DIAG_QUERY_SAMPLE_STRIDE)
#define CAL00P_DIAG_QUERY_EVENT_STRIDE 9U

enum {
    CAL00P_EVENT_ARM = 1U,
    CAL00P_EVENT_MARK = 2U,
    CAL00P_EVENT_NSLEEP_LOW = 3U,
    CAL00P_EVENT_NSLEEP_HIGH = 4U,
    CAL00P_EVENT_NFAULT_EXTI = 5U,
    CAL00P_EVENT_NFAULT_START_LOW = 6U,
    CAL00P_EVENT_BUS_FAULT = 7U,
    CAL00P_EVENT_VM_DELTA = 8U,
    CAL00P_EVENT_NSLEEP_AUTO_LOW = 9U,
    CAL00P_EVENT_SEAL = 10U
};

void cal00p_diag_init(uint32_t resetFlags);
bool cal00p_diag_arm(uint8_t trialCode, uint32_t nowMs);
bool cal00p_diag_is_active(void);
bool cal00p_diag_is_sealed(void);
bool cal00p_diag_seal(void);
bool cal00p_diag_release(void);
void cal00p_diag_mark(uint32_t nowMs, bool driverFaultLatched,
                      bool pwmStopLatched, uint8_t busFault);
void cal00p_diag_poll(uint32_t nowMs, bool driverFaultLatched,
                      bool pwmStopLatched, uint8_t busFault);
void cal00p_diag_record_event(uint16_t type, uint16_t value, uint32_t nowMs,
                              uint32_t cycles, uint32_t pins, uint32_t bdtr,
                              bool driverFaultLatched, bool pwmStopLatched,
                              uint8_t busFault);
bool cal00p_diag_read(uint32_t index, int32_t *value);

#endif
