#include <assert.h>
#include <stdio.h>
#include "platform_adc.h"
#include "app.c"

uint32_t hostTick;
host_dwt_t hostDwt;
host_gpio_t hostGpioB = {.IDR = DRV_NFAULT_Pin};
host_tim_t hostTim1;
host_tim_t hostTim2;
static bool enabled;
#ifdef F06_Q_STEP_BENCH
static uint32_t subTickCycles, mockStopCycles;
static bool faultAtCommit;
static platform_pwm_commit_result_t commitResult;
volatile uint32_t g_pwmWriteTimerCount = BOARD_SAMPLE_TRIGGER_TICKS + 100U;
#endif
static unsigned probeStarts;
bool platform_sleep_probe_start(void) { ++probeStarts; return true; }
void platform_sleep_probe_poll(void) {}
uint32_t platform_sleep_probe_read(unsigned field) { return field + 1U; }
static uint32_t pwmFailure;
static service_encoder_sample_t encoder = {.valid=true, .speedValid=true};
static service_bus_voltage_sample_t busSample = {.state=SERVICE_BUS_VOLTAGE_NORMAL, .voltageV=24};
static bool loaded = true;

bool platform_pwm_start_test(void) { return false; }
bool platform_pwm_start_f06(void)
{
    if (pwmFailure != 0U) return false;
    hostTim1.CR1 |= TIM_CR1_CEN;
    hostTim1.BDTR |= TIM_BDTR_MOE;
    hostGpioB.IDR |= DRV_NSLEEP_OC_EN_Pin;
    enabled = true;
    return true;
}
uint32_t platform_pwm_start_failure(void) { return pwmFailure; }
void platform_pwm_stop(void)
{
    hostTim1.CR1 &= ~TIM_CR1_CEN;
    hostTim1.BDTR &= ~TIM_BDTR_MOE;
    hostGpioB.IDR &= ~DRV_NSLEEP_OC_EN_Pin;
    enabled = false;
#ifdef F06_Q_STEP_BENCH
    subTickCycles += mockStopCycles;
#endif
}
bool platform_pwm_cal00p_lock_inputs(void) { return false; }
bool platform_pwm_cal00p_set_driver_awake(bool awake) { (void)awake; return false; }
bool platform_adc_read_raw(uint16_t values[PLATFORM_ADC_RAW_CHANNEL_COUNT])
{
    (void)values;
    return false;
}
static bool injectPending;
pwm_stop_sample_t platform_pwm_sample(void)
{
#ifdef F06_Q_STEP_BENCH
    return (pwm_stop_sample_t){hostTick, platform_time_now_cycles(), enabled ? 11U : 2U};
#else
    return (pwm_stop_sample_t){hostTick, 0x12345678U, injectPending ? 4U : 2U};
#endif
}
void platform_pwm_stop_traced(volatile pwm_stop_sample_t *s)
{
    s[0] = (pwm_stop_sample_t){hostTick, 0xfffffff0U, 11U};
    s[1] = (pwm_stop_sample_t){hostTick, 3U, 3U};
    platform_pwm_stop();
    s[2] = platform_pwm_sample();
}
bool platform_pwm_is_driver_enabled(void) { return enabled; }
bool platform_pwm_is_test_running(void) { return false; }
bool platform_pwm_is_stopped(void) { return !enabled; }
platform_pwm_commit_result_t platform_pwm_stage_duty(float a,float b,float c)
{
    (void)a; (void)b; (void)c;
#ifdef F06_Q_STEP_BENCH
    if (faultAtCommit) {
        app_on_driver_fault(true, platform_time_now_cycles(), 0U, TIM1->BDTR);
    }
    return commitResult;
#else
    return PLATFORM_PWM_COMMIT_OK;
#endif
}
uint32_t platform_time_now_cycles(void)
{
#ifdef F06_Q_STEP_BENCH
    return hostTick * 170000U + subTickCycles;
#else
    return hostTick * 170000U;
#endif
}
bool service_encoder_poll(void)
{
    static uint32_t lastTick;
    if (hostTick == lastTick) return false;
    lastTick = hostTick;
    return true;
}
service_encoder_sample_t service_encoder_get_sample(void) { return encoder; }
void service_bus_voltage_poll(uint32_t now) { (void)now; }
service_bus_voltage_sample_t service_bus_voltage_get_sample(uint32_t now)
{ (void)now; return busSample; }
bool service_bus_voltage_requires_shutdown(service_bus_voltage_state_t state, bool on)
{ return on && state != SERVICE_BUS_VOLTAGE_NORMAL; }
bool service_calibration_store_save(const uint16_t offset[3]) { (void)offset; return false; }
calibration_store_state_t service_calibration_store_get_state(void)
{ return loaded ? CALIBRATION_STORE_LOADED : CALIBRATION_STORE_EMPTY; }
void service_telemetry_on_tick(void) {}
void service_telemetry_poll(float a,float b,uint8_t c,int32_t d)
{ (void)a; (void)b; (void)c; (void)d; }
bool platform_uart_receive_byte(uint8_t *data) { (void)data; return false; }
bool platform_fdcan_receive(platform_fdcan_frame_t *f) { (void)f; return false; }
bool platform_fdcan_can_send(void) { return false; }
bool platform_fdcan_send(const platform_fdcan_frame_t *f) { (void)f; return false; }
void d02_pwm_on_sample(void) {}
bool platform_pwm_start_adc_only(void) { return false; }
uint32_t platform_adc_injected_snapshot(uint16_t raw[3])
{
    raw[0] = raw[1] = raw[2] = 2048U;
    return 0U;
}

static int request(uint8_t op, int value)
{
    return app_execute_uart_command((service_command_t){.opcode=op,.sequence=101,.value=value});
}

static void refresh(void)
{
    encoder.sampleCycles = platform_time_now_cycles();
    hostDwt.CYCCNT = encoder.sampleCycles;
    app_poll();
}

static void mock_encoder_start(uint16_t tx, uint32_t deadline, platform_spi_done_t done)
{
    (void)tx;
    (void)deadline;
    done(PLATFORM_SPI_RX_TIMEOUT, 0U, 0U);
}

int main(void)
{
    platform_encoder_init(mock_encoder_start);
    const int pulse = 512 + (500 << 12);
    assert(request(0x1f,0)==-3);
    busSample.voltageV = 22;
    assert(request(0x1f,0x530001)==-2);
    busSample.voltageV = 24;
    g_driverFaultLatched = true;
    assert(request(0x1f,0x530001)==-2 && !probeStarts);
    g_driverFaultLatched = false;
    assert(app_execute_command((service_command_t){.opcode=0x1f,.value=0x530001})==-1);
    assert(request(0x1f,0x530001)==0 && g_pwmStopLatched && !enabled);
    assert(request(0x1f,0x530001)==-2 && probeStarts==1);
    assert(request(0x1c,pulse)==-2 && (g_commandReadback & 2));
    for(int i=0;i<4;++i) assert(request(0x1e,40+i)==0 && g_commandReadback==i+1);
    assert(request(0x1e,44)==0 && g_commandReadback==0);
    g_pwmStopLatched = false; /* simulated reset */
    puts("S UART only, interlock, one-shot and readback PASS");
    hostTick = UINT32_MAX - 2000U;
    refresh();
    assert(request(0x1c,pulse) == -2 && g_commandReadback == 7680);
    for (int i=0; i<4; ++i) assert(request(0x50+i,i%2 ? 1382300 : 725) == 0);
    assert(request(0x1c,pulse + 3*512) == -3 && !enabled);
    assert(request(0x1c,pulse) == 0 && enabled);
    const uint16_t raw[] = {2042,2043,2043};
    for (int i=0; i<600; ++i) {
        ++hostTick;
        app_on_current_sample(raw);
        app_on_tick();
        refresh();
    }
    assert(!enabled && g_f06StopReason == 14);
    assert(request(0x1e,12)==0 && g_commandReadback==1);
    assert(request(0x1e,13)==0 && !g_commandReadback);
    assert(request(0x1e,16)==0 && g_commandReadback==65520);
    assert(request(0x1e,17)==0 && g_commandReadback==65535);
    assert(request(0x1e,18)==0 && g_commandReadback==11);
    assert(request(0x1e,23)==0 && g_commandReadback==3);
    assert(request(0x1e,33)==0 && g_commandReadback==2);
    assert(request(0x1e,39)==-3 && request(0x1e,-1)==-3);
    hostTick += 4999U;
    refresh();
    assert(request(0x1c,pulse+60) == -2 && g_commandReadback == 16384);
    assert(request(0x1e,2) == 0 && g_commandReadback == 1);
    ++hostTick;
    refresh();
    assert(request(0x1c,pulse+60) == 0 && enabled);
    assert(request(0x1c,pulse) == -2 && (g_commandReadback & 1));
    assert(request(0x30,0) == 0 && !enabled);
    hostTick += 46844U;
    refresh();
    pwmFailure = 4;
    assert(request(0x1c,pulse+60) == -2 && g_commandReadback == (4 << 15));
    assert(request(0x30,0) == 0 && request(0x1e,0) == 0 && g_commandReadback == (4 << 15));
    pwmFailure = 0;
    hostTick += 6U;
    assert(request(0x1c,pulse+60) == -2 && g_commandReadback == 128);
    refresh();
    loaded = false;
    assert(request(0x1c,pulse) == -2 && g_commandReadback == 256);
    loaded = true;
    encoder.speedRadS = 0.08f;
    assert(request(0x1c,pulse) == -2 && g_commandReadback == 8192);
    encoder.speedRadS = 0;
    assert(request(0x1d,400) == -3 && !enabled);
    assert(request(0x1d,100) == 0 && enabled);
    for (unsigned i=0; i<11000 && enabled; ++i) {
        ++hostTick;
        encoder.raw = (uint16_t)roundf(g_cal.target * 16384.0f / (14.0f * 6.28318530718f));
        uint16_t phase[3];
        for (unsigned k=0;k<3;k++) {
            phase[k] = (uint16_t)(raw[k] - roundf(12.4f*cosf(g_cal.target - k*2.0943951f)));
        }
        app_on_current_sample(phase);
        app_on_tick();
        refresh();
    }
    assert(!enabled && g_f06StopReason == 18 && g_calVerified);
    assert(request(0x1e,7) == 0 && g_commandReadback >= 0);
    assert(!service_calibration_get_snapshot().electricalReferenceValid);
    hostTick += 5001;
    refresh();
    assert(request(0x1d,100) == 0 && enabled);
    assert(request(0x1e,7) == 0 && g_commandReadback == -1);
    hostTick += CAL_TOTAL_MS;
    g_f06SampleMs = g_f06BusPollMs = hostTick;
    app_on_tick();
    assert(!enabled && g_pwmStopLatched && g_f06StopReason == 9);
    /* 在主机中分别模拟三次独立启动。 */
    for (unsigned scenario=0; scenario<3; ++scenario) {
        g_driverFaultLatched = g_pwmStopLatched = false;
        enabled = g_f06Running = g_f06Fixed = true;
        g_f06StopReason = 0;
        injectPending = scenario==1;
        if (scenario!=0) {
            g_f06StopReason = 14;
            app_stop_pwm(false);
            assert(g_stopTrace[3].flags==(injectPending ? 4U : 2U));
            if (scenario==2) hostTick += 300000;
        }
        const uint32_t generation = g_stopGeneration;
        app_on_driver_fault(true,0xabcd1234U,enabled ? 1024U : 0U,enabled ? TIM_BDTR_MOE : 0U);
        assert(!enabled && g_driverFaultLatched && g_pwmStopLatched);
        assert(request(0x1e,13)==0 && g_commandReadback==1);
        assert(request(0x1e,38)==0 && g_commandReadback==(scenario==0 ? 29 : 3588));
        assert(request(0x1c,pulse)==-2 && (g_commandReadback&6)==6);
        app_on_driver_fault(true,12U,0U,0U);
        assert(g_stopGeneration==generation);
        assert(request(0x1e,36)==0 && g_commandReadback==0x1234);
        assert(request(0x1e,37)==0 && g_commandReadback==0xabcd);
    }
    g_driverFaultLatched = false;
    app_on_driver_fault(false,0U,0U,0U);
    assert(g_driverFaultLatched && !(g_stopTrace[4].flags & 4U));
    g_driverFaultLatched = g_pwmStopLatched = false; /* simulated reset */
    for (unsigned i = 0; i < 10; ++i) {
        app_on_driver_exti(i, 0U, 0U, false);
        assert(!g_driverFaultLatched && !g_pwmStopLatched);
    }
    assert(request(0x1e,44) == 0 && g_commandReadback == 10);

    for (unsigned i = 0; i < 10; ++i) {
        hostTick += 5001U;
        refresh();
        assert(request(0x1c, pulse) == 0 && enabled);
        for (unsigned ms = 0; ms < 600; ++ms) {
            ++hostTick;
            app_on_current_sample(raw);
            app_on_tick();
            refresh();
        }
        assert(!enabled && g_f06StopReason == 14);
        app_on_driver_exti(hostDwt.CYCCNT, hostGpioB.IDR, hostTim1.BDTR, false);
        assert(!g_driverFaultLatched && !g_pwmStopLatched);
    }
    assert(request(0x1e,44) == 0 && g_commandReadback == 20);

    for (unsigned i = 0; i < 3; ++i) {
        g_driverFaultLatched = g_pwmStopLatched = false; /* simulated reset */
        hostTick += 5001U;
        refresh();
        assert(request(0x1c, pulse) == 0 && enabled);
        app_on_driver_exti(hostDwt.CYCCNT, DRV_NSLEEP_OC_EN_Pin, TIM_BDTR_MOE, false);
        assert(!enabled && g_driverFaultLatched && g_pwmStopLatched);
    }
    g_driverFaultLatched = g_pwmStopLatched = false; /* simulated reset */
    app_on_driver_exti(hostDwt.CYCCNT, DRV_NFAULT_Pin, 0U, true);
    assert(g_driverFaultLatched && g_pwmStopLatched);
    assert(request(0x1e,44) == 0 && g_commandReadback == 20);
    puts("nFAULT: 10 sleep events, 10 normal pulses, 3 running faults and pre-sleep pending PASS");
    puts("F06 first fault, pending, idle, boot and split readback PASS");
    puts("F06 app: repeated starts, wrap, cooldown, faults, feedback age, scan deadline PASS");
    return 0;
}
