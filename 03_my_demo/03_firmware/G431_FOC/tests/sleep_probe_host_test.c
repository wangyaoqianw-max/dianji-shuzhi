/* Compile the real platform path against STM32 register layouts in RAM. */
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#define __CORE_CM4_H_GENERIC
#define __CMSIS_GENERIC
#define __IO volatile
#define __I volatile
#define __O volatile
#include "stm32g431xx.h"
#undef TIM1
#undef TIM2
#undef GPIOA
#undef GPIOB
#undef DBGMCU
#undef EXTI
static TIM_TypeDef t1,t2;
static GPIO_TypeDef a,b;
static EXTI_TypeDef exti;
static DBGMCU_TypeDef dbg;
static struct { uint32_t CYCCNT; } mockDwt;
#define TIM1 (&t1)
#define TIM2 (&t2)
#define GPIOA (&a)
#define GPIOB (&b)
#define DBGMCU (&dbg)
#define EXTI (&exti)
#define DWT (&mockDwt)
#define SET_BIT(x,m) ((x)|=(m))
#define CLEAR_BIT(x,m) ((x)&=~(m))
#define MODIFY_REG(x,m,v) ((x)=((x)&~(m))|(v))
#define __HAL_RCC_TIM1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM2_CLK_ENABLE() ((void)0)
#define __HAL_GPIO_EXTI_GET_IT(m) (exti.PR1 & (m))
typedef struct { unsigned Pin,Mode,Alternate; } GPIO_InitTypeDef;
#define GPIO_PIN_0 1U
#define GPIO_PIN_1 2U
#define GPIO_PIN_7 128U
#define GPIO_PIN_8 256U
#define GPIO_PIN_9 512U
#define GPIO_PIN_10 1024U
#define GPIO_MODE_AF_PP 2
#define GPIO_AF6_TIM1 6
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define DRV_NSLEEP_OC_EN_GPIO_Port GPIOB
#define DRV_NSLEEP_OC_EN_Pin GPIO_PIN_10
#define DRV_NFAULT_Pin 2048U
#define HAL_GPIO_Init(p,c) ((void)(c))
#define HAL_GPIO_ReadPin(p,m) (!!((p)->IDR & (m)))
static bool faultOnWake;
static void write_pin(GPIO_TypeDef *port, uint32_t pin, unsigned value)
{
    MODIFY_REG(port->ODR, pin, value ? pin : 0U);
    MODIFY_REG(port->IDR, pin, value ? pin : 0U);
    if (faultOnWake && value && pin == DRV_NSLEEP_OC_EN_Pin) {
        assert(!(t1.BDTR & TIM_BDTR_MOE));
        port->IDR &= ~DRV_NFAULT_Pin;
        exti.PR1 |= DRV_NFAULT_Pin;
    }
}
#define HAL_GPIO_WritePin(p,m,v) write_pin(p,m,v)
uint32_t hostTick;
#include "../04_implementation/impl_mcu/impl_pwm/platform_pwm_g431.c"

static void fresh(void)
{
    probeState=probeEvidence=0;
    a=(GPIO_TypeDef){0};
    b=(GPIO_TypeDef){.MODER=GPIO_MODER_MODE10_0,.IDR=DRV_NFAULT_Pin};
    t1=(TIM_TypeDef){0};
    t2=(TIM_TypeDef){0};
    mockDwt.CYCCNT=0xfffffff0U;
    exti.PR1=0;
    faultOnWake=false;
    g_cal00pLock=false;
    g_faultPendingBeforeSleep=false;
}

int main(void)
{
    fresh();
    t1.BDTR=TIM_BDTR_MOE;
    assert(!platform_sleep_probe_start());
    t1.BDTR=0;
    exti.PR1=DRV_NFAULT_Pin;
    assert(!platform_sleep_probe_start());
    fresh();
    a.IDR=GPIO_PIN_8;
    assert(!platform_sleep_probe_start() && !t2.CR1);
    fresh();
    assert(platform_sleep_probe_start() && probe_clamped());
    assert(t2.CR1==(TIM_CR1_OPM|TIM_CR1_CEN) && t2.CCER==TIM_CCER_CC3E);
    assert(t2.PSC==169 && t2.CCR3==100 && t2.ARR==599 && !t2.SMCR);
    assert(t2.CCMR2==(7U<<4) && (b.MODER&GPIO_MODER_MODE10)==GPIO_MODER_MODE10_1);
    b.IDR|=GPIO_PIN_10;
    mockDwt.CYCCNT+=20000;
    platform_sleep_probe_poll();
    b.IDR&=~GPIO_PIN_10;
    t2.CR1&=~TIM_CR1_CEN;
    t2.SR=TIM_SR_CC3IF|TIM_SR_UIF;
    platform_sleep_probe_poll();
    assert(probeState==2 && probeEvidence==7 && !t2.CCER && probe_clamped());
    assert(!platform_sleep_probe_start() && !platform_pwm_start_f06() && !platform_pwm_start_test());
    for (int i=0;i<4;i++) {
        fresh();
        assert(platform_sleep_probe_start());
        if(i==0) platform_pwm_stop();
        if(i==1) exti.PR1=DRV_NFAULT_Pin;
        if(i==2) mockDwt.CYCCNT+=170000;
        if(i==3) b.IDR|=GPIO_PIN_1;
        platform_sleep_probe_poll();
        assert(probeState==4 && !t2.CR1 && !t2.CCER);
        assert((b.MODER&GPIO_MODER_MODE10)==GPIO_MODER_MODE10_0 && !(b.ODR&GPIO_PIN_10));
    }
    for (unsigned i = 0; i < 10; ++i) {
        fresh();
        assert(platform_pwm_start_f06());
        assert((b.IDR & GPIO_PIN_10) && (t1.BDTR & TIM_BDTR_MOE));
        platform_pwm_stop();
        assert(platform_pwm_is_stopped());
        assert(!platform_pwm_take_fault_pending_before_sleep());
        assert(platform_pwm_start_f06());
        exti.PR1 = DRV_NFAULT_Pin;
        platform_pwm_stop();
        assert(platform_pwm_is_stopped());
        assert(platform_pwm_take_fault_pending_before_sleep());
        assert(!platform_pwm_take_fault_pending_before_sleep());
        assert(exti.PR1 & DRV_NFAULT_Pin);
        assert(!platform_pwm_start_f06());
        fresh();
        faultOnWake = true;
        assert(!platform_pwm_start_f06());
        assert(platform_pwm_is_stopped() && !(t1.BDTR & TIM_BDTR_MOE));
        assert(platform_pwm_take_fault_pending_before_sleep());
    }
    puts("S platform: clamp, OPM registers, wrap, abort, timeout and exclusion PASS");
    puts("PWM sleep and wake: 10 repeats, pending fault preserved, wake fault blocks MOE PASS");
}
