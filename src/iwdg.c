/*
 * iwdg.c — Шаг 2.5a: аппаратный сторожевой таймер IWDG1.
 *
 * Канон API и расчёты — src/iwdg.h. IWDG1 не имеет бита тактирования в
 * RCC_APB1LENR (RM0433): счётчик живёт от LSI достаточно включить сам LSI
 * (__HAL_RCC_LSI_ENABLE, ожидание RCC_FLAG_LSIRDY); HAL_IWDG_Init только
 * пишет PR/RLR/WINR и запускает ключом 0xCCCC (stm32h7xx_hal_iwdg.c:191-220).
 *
 * Window = 0xFFF: значение больше reload (800), поэтому любая подкормка
 * (KR = 0xAAAA) принимается: счётчик никогда не падает ниже 4095, оконный
 * запрет на раннюю подкормку недостижим, сброс от окна невозможен.
 *
 * "Тихих" сбоев нет: отказ LSI или HAL увеличивает счётчик iwdg_errors(),
 * "Тихих" сбоев нет: отказ LSI или HAL увеличивает счётчик iwdg_errors(),
 * iwdg_init() возвращает 1, main реагирует через Error_Handler().
 */
#include "iwdg.h"

#include "stm32h7xx_hal.h"

/* LSI typ 32 кГц (диапазон 17..47 кГц): /64 -> reload 800 -> 1.09..3.01 с,
   nominal 1.60 с. Главный цикл кормит каждую итерацию (~единицы мс). */
#define IWDG_PRESCALER IWDG_PRESCALER_64
#define IWDG_RELOAD 800UL
#define IWDG_WINDOW 0xFFFUL

static IWDG_HandleTypeDef s_hiwdg;
static uint32_t s_errors;
static uint8_t s_started;

uint8_t iwdg_init(void)
{
    uint32_t t0;

    s_errors = 0UL;
    s_started = 0U;

    __HAL_RCC_LSI_ENABLE();
    t0 = HAL_GetTick();
    while (__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY) == 0UL) {
        if ((HAL_GetTick() - t0) >= 100UL) {
            s_errors++;
            return 1U;
        }
    }

    s_hiwdg.Instance = IWDG1;
    s_hiwdg.Init.Prescaler = IWDG_PRESCALER;
    s_hiwdg.Init.Reload = IWDG_RELOAD;
    s_hiwdg.Init.Window = IWDG_WINDOW;
    if (HAL_IWDG_Init(&s_hiwdg) != HAL_OK) {
        s_errors++;
        return 1U;
    }
    s_started = 1U;
    return 0U;
}

void iwdg_refresh(void)
{
    if (s_started == 0U) {
        s_errors++;
        return;
    }
    if (HAL_IWDG_Refresh(&s_hiwdg) != HAL_OK) {
        s_errors++;
    }
}

uint32_t iwdg_errors(void)
{
    return s_errors;
}
