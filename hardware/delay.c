      
#include "delay.h"

void Delay_Init(void)
{
    SystemCoreClockUpdate();
}

void Delay_ms(uint32_t ms)
{
    SysTick->CTRL = 0;
    SysTick->LOAD = SystemCoreClock / 1000U - 1U;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while(ms--)
    {
        while((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
        }
    }

    SysTick->CTRL = 0;
}

    