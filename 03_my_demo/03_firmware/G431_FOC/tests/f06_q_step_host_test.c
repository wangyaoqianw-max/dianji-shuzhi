#define main f06_start_regression_main
#include "f06_start_host_test.c"
#undef main

static const uint16_t quiet[3] = {2048, 2048, 2048};
#define NEXT_SAMPLE (BOARD_SAMPLE_PERIOD_TICKS)

static void advance(uint32_t cycles)
{
    subTickCycles += cycles;
    hostTick += subTickCycles / (BOARD_TIMER_CLOCK_HZ / 1000U);
    subTickCycles %= BOARD_TIMER_CLOCK_HZ / 1000U;
}

static void qualify(void)
{
    /* Reset in the fixture only, after inspecting the previous stop. */
    assert(!enabled);
    g_pwmStopLatched = g_driverFaultLatched = false;
    g_busFault = 0U;
    g_f06StopReason = 0U;
    encoder.raw = 1200U;
    encoder.valid = encoder.speedValid = true;
    encoder.speedRadS = 0.0f;
    busSample.state = SERVICE_BUS_VOLTAGE_NORMAL;
    commitResult = PLATFORM_PWM_COMMIT_OK;
    faultAtCommit = false;
    hostTick += F06_FIXED_COOLDOWN_MS + 2U;
    subTickCycles = 0U;
    for (unsigned i = 0; i < 102; ++i) {
        ++hostTick;
        refresh();
    }
    assert(request(0x27, 3598335) == 0);
    assert(request(0x50, 725) == 0);
    assert(request(0x51, 1105840) == 0);
    assert(request(0x52, 725) == 0);
    assert(request(0x53, 1382300) == 0);
}

static void sample(const uint16_t raw[3])
{
    advance(NEXT_SAMPLE);
    if (subTickCycles == 0U) refresh();
    app_on_current_sample(raw);
    if (subTickCycles < NEXT_SAMPLE) app_on_tick();
}

static void assert_stopped(uint32_t reason, uint32_t fault, bool latched)
{
    assert(!enabled && !g_qStepActive && !g_f06Running && !g_controlTest);
    assert(!(TIM1->CR1 & TIM_CR1_CEN) && !(TIM1->BDTR & TIM_BDTR_MOE));
    assert(!(GPIOB->IDR & DRV_NSLEEP_OC_EN_Pin));
    assert(g_f06QStopReason == reason && g_f06QFault == fault);
    assert(g_pwmStopLatched == latched);
    assert(g_f06QStoppedCycles - g_f06QStopRequestCycles == mockStopCycles);
    float status[SERVICE_MOTOR_STATUS_CHANNELS];
    service_motor_read_status(status);
    assert(status[0] == 0.0f && status[1] == 0.0f);
    if (latched) assert(request(0x28, 6025) == -2 && !enabled);
}

static void complete(int value, bool wrap)
{
    if (wrap) {
        hostTick = UINT32_MAX / (BOARD_TIMER_CLOCK_HZ / 1000U) - F06_FIXED_COOLDOWN_MS - 108U;
    }
    qualify();
    assert(request(0x28, value) == 0 && enabled);
    for (unsigned i = 0; i < 151 && enabled; ++i) sample(quiet);
    assert_stopped(Q_STEP_STOP_COMPLETE, MOTOR_FAULT_NONE, false);
    assert(g_f06QEdgeFlags == 3U);
    assert(g_f06QRiseCycles - g_f06QArmCycles == Q_STEP_ZERO_BEFORE);
    assert(g_f06QFallCycles - g_f06QRiseCycles == Q_STEP_HOLD);
    assert(g_f06QStopRequestCycles - g_f06QFallCycles == Q_STEP_ZERO_AFTER);
    if (wrap) assert(g_f06QRiseCycles < g_f06QArmCycles);
    assert(g_f06QTraceCount == 129U);
    unsigned high = 0;
    for (unsigned i = 0; i < g_f06QTraceCount; ++i) {
        const volatile f06_q_step_row_t *row = &g_f06QTrace[i];
        const bool pulse = row->cycles - g_f06QRiseCycles < Q_STEP_HOLD;
        assert(row->idRefMa == 0 && row->iqRefMa == (pulse ? (value > 0 ? 25 : -25) : 0));
        assert(row->encoder == encoder.raw && row->raw[0] == quiet[0]);
        assert(row->feedbackAgeCycles < BOARD_TIMER_CLOCK_HZ / 1000U);
        assert(row->pwmMarginTicks > 0U && isfinite(row->idA) && isfinite(row->iqA));
        if (pulse) ++high;
        if (i) assert(row->cycles - g_f06QTrace[i-1].cycles == NEXT_SAMPLE);
    }
    assert(high == 60U);
    assert(request(0x28, value) == -2);
    for (unsigned i = 0; i < 130; ++i) {
        ++hostTick;
        refresh();
    }
    assert(g_f06QPostCount >= 118U && g_f06QPostCount <= 120U);
    const uint32_t postCount = g_f06QPostCount;
    assert(!g_qStepPostActive);
    hostTick += UINT32_MAX / (BOARD_TIMER_CLOCK_HZ / 1000U) - 120U;
    refresh();
    assert(g_f06QPostCount == postCount);
    printf("Q %d: 129 rows, 60 pulse rows, 2 ms zero, wrap=%d, mock stop %lu cycles\n",
           value, wrap, (unsigned long)mockStopCycles);
}

int main(void)
{
    platform_encoder_init(mock_encoder_start);
    mockStopCycles = 17U;
    complete(6025, false);
    complete(-6025, true);

    qualify();
    assert(request(0x51, 1) == 0 && request(0x28, 6025) == -2 && !enabled);
    assert(request(0x51, 1105840) == 0);
    assert(request(0x27, 1000) == 0 && request(0x28, 6025) == -2 && !enabled);
    assert(request(0x27, 3598335) == 0);
    assert(request(0x28, 6025) == 0);
    assert(request(0x28, -100120) == -3);
    assert_stopped(Q_STEP_STOP_BAD_REQUEST, MOTOR_FAULT_NONE, true);
    const int illegal[] = {0, 6050, 8050, 8080, 10120, INT32_MIN, INT32_MAX};
    for (unsigned i = 0; i < sizeof(illegal)/sizeof(illegal[0]); ++i) {
        qualify();
        assert(request(0x28, illegal[i]) == -3 && !enabled && g_pwmStopLatched);
    }
    puts("Q fixed PI/zero, invalid parameters including L2-L4, latch and retry refusal PASS");

    qualify();
    assert(request(0x28, 6025) == 0);
    advance(2U * NEXT_SAMPLE);
    app_on_current_sample(quiet);
    assert_stopped(Q_STEP_STOP_DEADLINE, MOTOR_FAULT_SAMPLE_TIMEOUT, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    for (unsigned i = 0; i < 55; ++i) sample(quiet);
    advance(5U * NEXT_SAMPLE);
    app_on_tick();
    assert_stopped(Q_STEP_STOP_DEADLINE, MOTOR_FAULT_SAMPLE_TIMEOUT, true);
    assert(g_f06QStoppedCycles - g_f06QRiseCycles == 10U * NEXT_SAMPLE + mockStopCycles);
    puts("Q missing sample: ADC gap 200 us and simulated tick fallback, no retry PASS");

    qualify();
    assert(request(0x28, 6025) == 0);
    sample(NULL);
    assert_stopped(7U, MOTOR_FAULT_CURRENT_INVALID, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    const uint16_t highCurrent[] = {0U, 2048U, 2048U};
    sample(highCurrent);
    assert_stopped(7U, MOTOR_FAULT_PHASE_CURRENT, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    service_motor_set_angle(0, 1, 0, 0, true, true, platform_time_now_cycles() - BOARD_TIMER_CLOCK_HZ / 100U);
    sample(quiet);
    assert_stopped(7U, MOTOR_FAULT_ENCODER_STALE, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    encoder.valid = false;
    ++hostTick;
    refresh();
    assert_stopped(7U, MOTOR_FAULT_ENCODER_INVALID, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    encoder.speedRadS = 4.1f;
    for (unsigned i = 0; i < 10; ++i) sample(quiet);
    assert_stopped(7U, MOTOR_FAULT_SPEED_LIMIT, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    encoder.raw += 195;
    ++hostTick;
    refresh();
    assert_stopped(15U, MOTOR_FAULT_NONE, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    busSample.state = SERVICE_BUS_VOLTAGE_UNDERVOLTAGE;
    refresh();
    assert_stopped(Q_STEP_STOP_FAULT, MOTOR_FAULT_BUS_UNDERVOLTAGE, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    commitResult = PLATFORM_PWM_COMMIT_LATE;
    sample(quiet);
    assert_stopped(7U, MOTOR_FAULT_PWM_LATE, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    for (unsigned i = 0; i < 49; ++i) sample(quiet);
    faultAtCommit = true;
    sample(quiet);
    assert_stopped(Q_STEP_STOP_FAULT, MOTOR_FAULT_DRIVER, true);
    assert(g_f06QEdgeFlags == 0U && g_f06QTraceCount == 49U);
    puts("Q injected ADC/phase/encoder/age/speed/travel/bus/PWM/driver stops PASS");

    qualify();
    assert(request(0x28, 6025) == 0);
    assert(request(0x28, -6025) == -2);
    assert_stopped(Q_STEP_STOP_BAD_REQUEST, MOTOR_FAULT_NONE, true);
    qualify();
    assert(request(0x28, 6025) == 0);
    assert(request(0x30, 0) == 0);
    assert_stopped(Q_STEP_STOP_ABORT, MOTOR_FAULT_NONE, false);
    qualify();
    assert(request(0x28, 6025) == 0);
    assert(request(0x02, 0) == 0);
    assert_stopped(Q_STEP_STOP_ABORT, MOTOR_FAULT_NONE, true);
    puts("Q overlap, normal abort and latched abort PASS");
    return 0;
}
