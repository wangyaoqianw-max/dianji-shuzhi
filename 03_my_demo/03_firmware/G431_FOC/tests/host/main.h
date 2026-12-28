#include <stdint.h>
extern uint32_t hostTick;
#define HAL_GetTick() hostTick
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
