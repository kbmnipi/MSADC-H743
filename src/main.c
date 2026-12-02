#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "stm32h7xx_hal.h"

#include "spi_comm.h"

#define MSADC_AD7_PIN GPIO_PIN_0
#define MSADC_AD7_PORT GPIOD
#define MSADC_LED_PIN GPIO_PIN_3
#define MSADC_LED_PORT GPIOE
#define MSADC_KEY_PIN GPIO_PIN_13
#define MSADC_KEY_PORT GPIOC

extern uint32_t _sidtcm[];
extern uint32_t _sdtcm[];
extern uint32_t _edtcm[];
extern uint32_t _sdtcm_bss[];
extern uint32_t _edtcm_bss[];

static UART_HandleTypeDef huart3;
static volatile uint32_t msadc_init_error;
static volatile uint8_t msadc_led_on;
static volatile uint8_t msadc_key_prev;

static void Error_Handler(void)
{
    msadc_init_error++;
    while (1) {
    }
}

static void msadc_dtcm_init(void)
{
    uint32_t *dst;
    const uint32_t *src;

    for (dst = _sdtcm, src = _sidtcm; dst < _edtcm; dst++, src++) {
        *dst = *src;
    }
    for (dst = _sdtcm_bss; dst < _edtcm_bss; dst++) {
        *dst = 0U;
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef periph = {0};

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
    }

    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_MEDIUMHIGH);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSE;
    osc.HSEState = RCC_HSE_ON;
    osc.LSEState = RCC_LSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 5;
    osc.PLL.PLLN = 96;
    osc.PLL.PLLP = 1;
    osc.PLL.PLLQ = 4;
    osc.PLL.PLLR = 2;
    osc.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
    osc.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    osc.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                    RCC_CLOCKTYPE_D1PCLK1 | RCC_CLOCKTYPE_D3PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider = RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider = RCC_HCLK_DIV2;
    clk.APB1CLKDivider = RCC_APB1_DIV2;
    clk.APB2CLKDivider = RCC_APB2_DIV2;
    clk.APB3CLKDivider = RCC_APB3_DIV2;
    clk.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }

    periph.PeriphClockSelection = RCC_PERIPHCLK_USART234578 |
                                  RCC_PERIPHCLK_SPI123;
    periph.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    periph.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef init = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    HAL_GPIO_WritePin(MSADC_AD7_PORT, MSADC_AD7_PIN, GPIO_PIN_SET);
    init.Pin = MSADC_AD7_PIN;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MSADC_AD7_PORT, &init);

    HAL_GPIO_WritePin(MSADC_LED_PORT, MSADC_LED_PIN, GPIO_PIN_RESET);
    init.Pin = MSADC_LED_PIN;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MSADC_LED_PORT, &init);

    init.Pin = MSADC_KEY_PIN;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLDOWN;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MSADC_KEY_PORT, &init);
}

static void MX_USART3_UART_Init(void)
{
    huart3.Instance = USART3;
    huart3.Init.BaudRate = 115200U;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;
    huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;

    if (HAL_UART_Init(&huart3) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef init = {0};

    if (huart->Instance != USART3) {
        return;
    }

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();

    init.Pin = GPIO_PIN_8;
    init.Mode = GPIO_MODE_AF_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &init);

    init.Pin = GPIO_PIN_9;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOD, &init);
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

static void msadc_uart_write(const char *text)
{
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)strlen(text), 1000U);
}

static void msadc_print_banner(void)
{
    char line[96];
    int len;

    len = snprintf(line, sizeof(line),
                   "MSADC-H743 SYS=%lu HCLK=%lu PCLK1=%lu\r\n",
                   (unsigned long)HAL_RCC_GetSysClockFreq(),
                   (unsigned long)HAL_RCC_GetHCLKFreq(),
                   (unsigned long)HAL_RCC_GetPCLK1Freq());
    if (len < 0) {
        Error_Handler();
        return;
    }
    if (len >= (int)sizeof(line)) {
        len = (int)sizeof(line) - 1;
    }

    if (HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 1000U) != HAL_OK) {
        Error_Handler();
    }
}

static void msadc_print_fpga(void)
{
    spi_comm_stats_t st;
    char line[128];
    int len;

    spi_comm_get_stats(&st);
    len = snprintf(line, sizeof(line),
                   "acc=%lu rej=%lu err=%lu late=%lu | C=%ld | ST=%02lX n=%lu | DG=%02lX n=%lu\r\n",
                   (unsigned long)st.accepted, (unsigned long)st.rejected,
                   (unsigned long)st.spi_errors, (unsigned long)st.late_rdy,
                   (long)st.last_sample, (unsigned long)st.status_byte,
                   (unsigned long)st.status_reads, (unsigned long)st.diag_byte,
                   (unsigned long)st.diag_reads);
    if (len < 0) {
        Error_Handler();
        return;
    }
    if (len >= (int)sizeof(line)) {
        len = (int)sizeof(line) - 1;
    }
    if (HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 1000U) != HAL_OK) {
        Error_Handler();
    }
}

int main(void)
{
    uint32_t led_due;
    uint32_t report_due;

    msadc_dtcm_init();

    HAL_Init();
    SystemClock_Config();

    if (HAL_InitTick(TICK_INT_PRIORITY) != HAL_OK) {
        Error_Handler();
    }

    MX_GPIO_Init();
    MX_USART3_UART_Init();
    msadc_print_banner();

    if (spi_comm_init() != 0UL) {
        Error_Handler();
    }

    led_due = HAL_GetTick();
    report_due = led_due;
    while (1) {
        uint32_t now = HAL_GetTick();
        uint8_t key_now;

        if ((now - report_due) >= 1000U) {
            report_due = now;
            msadc_print_fpga();
            spi_comm_request(SPI_COMM_REQ_STATUS);
            spi_comm_request(SPI_COMM_REQ_DIAG);
        }

        if ((now - led_due) >= 500U) {
            led_due = now;
            msadc_led_on = (uint8_t)!msadc_led_on;
            HAL_GPIO_WritePin(MSADC_LED_PORT, MSADC_LED_PIN,
                              msadc_led_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }

        key_now = (HAL_GPIO_ReadPin(MSADC_KEY_PORT, MSADC_KEY_PIN) == GPIO_PIN_SET) ? 1U : 0U;
        if (key_now && !msadc_key_prev) {
            msadc_uart_write("PC13 pressed\r\n");
        }
        msadc_key_prev = key_now;
    }
}
