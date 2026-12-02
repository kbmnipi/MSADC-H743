#include <stdint.h>

#include "stm32h7xx_hal.h"

/* Метки секций DTCM из ld/stm32h743vit6_msadc.ld.
   startup_stm32h743xx.S обнуляет только [_sbss.._ebss) в AXI SRAM,
   поэтому .dtcm/.dtcm_bss обнуляются явно до первого использования. */
extern uint32_t _sdtcm[];
extern uint32_t _edtcm[];
extern uint32_t _sdtcm_bss[];
extern uint32_t _edtcm_bss[];

static void msadc_dtcm_clear(void)
{
    volatile uint32_t *p;

    for (p = _sdtcm; p < _edtcm; p++) {
        *p = 0U;
    }
    for (p = _sdtcm_bss; p < _edtcm_bss; p++) {
        *p = 0U;
    }
}

int main(void)
{
    msadc_dtcm_clear();

    /* SystemClock_Config() (HSE 25 МГц -> 480 МГц, LSE, PLL1Q для SPI1) — Шаг 2.2 */
    HAL_Init();

    while (1) {
    }
}
