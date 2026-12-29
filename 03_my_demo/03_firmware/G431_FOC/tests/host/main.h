#include <stdint.h>

#ifdef F06_START_HOST_TEST
typedef struct {
    uint32_t CYCCNT;
} host_dwt_t;

typedef struct {
    uint32_t IDR;
} host_gpio_t;

typedef struct {
    uint32_t CR1;
    uint32_t CCER;
    uint32_t BDTR;
} host_tim_t;

extern host_dwt_t hostDwt;
extern host_gpio_t hostGpioB;
extern host_tim_t hostTim1;
extern host_tim_t hostTim2;

#define DWT (&hostDwt)
#define GPIOB (&hostGpioB)
#define TIM1 (&hostTim1)
#define TIM2 (&hostTim2)
#define DRV_NSLEEP_OC_EN_Pin (1U << 10)
#define DRV_NFAULT_Pin (1U << 11)
#define TIM_CR1_CEN (1U << 0)
#define TIM_CCER_CC1E (1U << 0)
#define TIM_CCER_CC1NE (1U << 2)
#define TIM_CCER_CC2E (1U << 4)
#define TIM_CCER_CC2NE (1U << 6)
#define TIM_CCER_CC3E (1U << 8)
#define TIM_CCER_CC3NE (1U << 10)
#define TIM_BDTR_MOE (1U << 15)
#endif

extern uint32_t hostTick;
#define HAL_GetTick() hostTick
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
