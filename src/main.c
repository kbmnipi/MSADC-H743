#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "stm32h7xx_hal.h"

#include "spi_comm.h"

#include "decimation.h"

#include "cal_store.h"

#include "st7735.h"

#include "iwdg.h"

/* Реле авто-нуля/калибровки на гребёнке PE7/PE8/PE9 (docs/HARDWARE_CONNECTIONS 3):
   PE7 = AD7 (DA4, авто-нуль на «мекку», LOW = замкнуто);
   PE8 = AD8 (DA9, подача U_ион через R17 = 2 кОм на 1—1′, LOW = замкнуто) — резерв;
   PE9 = AD6 (DA3, входной ключ в 1—1′, LOW = вход подключён) — резерв. */
#define MSADC_AD7_PIN GPIO_PIN_7
#define MSADC_AD7_PORT GPIOE
#define MSADC_LED_PIN GPIO_PIN_3
#define MSADC_LED_PORT GPIOE
#define MSADC_KEY_PIN GPIO_PIN_13
#define MSADC_KEY_PORT GPIOC

/* Сторожевой таймер потока данных (docs/04 6): проверка каждые 50 мс, расхождение
   принятых отсчётов с FORS_RATE * dt более +/-3 периода дважды подряд -> ресинк */
#define MSADC_WD_PERIOD_MS 50U
#define MSADC_WD_TOLERANCE 3

/* Отладочный отчёт USART3: раз в 1 с, дополнительно по готовности окна (не чаще) */
#define MSADC_REPORT_MS 1000U
#define MSADC_REPORT_WINDOW_MS 250U

/* Кнопка PC13: антидребезг 30 мс, короткое нажатие (< 2 с) = запуск Auto-Zero */
#define MSADC_KEY_DEBOUNCE_MS 30U
#define MSADC_KEY_LONG_MS 2000U

extern uint32_t _sidtcm[];
extern uint32_t _sdtcm[];
extern uint32_t _edtcm[];
extern uint32_t _sdtcm_bss[];
extern uint32_t _edtcm_bss[];

static UART_HandleTypeDef huart3;
static volatile uint32_t msadc_init_error;
static volatile uint8_t msadc_led_on;

static uint32_t msadc_wd_due;
static uint32_t msadc_wd_accepted_last;
static uint32_t msadc_wd_events;
static uint8_t msadc_wd_armed;
static uint8_t msadc_wd_miss;

static uint8_t msadc_key_raw;
static uint8_t msadc_key_state;
static uint32_t msadc_key_change_ms;
static uint32_t msadc_key_press_ms;

static uint32_t msadc_ev_windows;
static uint32_t msadc_ev_az;
static uint32_t msadc_ev_ref;
static uint32_t msadc_window_print_ms;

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
    uint8_t iwdg_rst;

    iwdg_rst = (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST) != 0UL) ? 1U : 0U;
    __HAL_RCC_CLEAR_RESET_FLAGS();

    len = snprintf(line, sizeof(line),
                   "MSADC-H743 SYS=%lu HCLK=%lu PCLK1=%lu RST=%s\r\n",
                   (unsigned long)HAL_RCC_GetSysClockFreq(),
                   (unsigned long)HAL_RCC_GetHCLKFreq(),
                   (unsigned long)HAL_RCC_GetPCLK1Freq(),
                   (iwdg_rst != 0U) ? "IWDG" : "PWR");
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

/* Сторожевой таймер потока данных (docs/04 6): принятые отсчёты против FORS_RATE * dt.
   Два подряд расхождения больше +/-3 периода -> запрос STATUS в ISR и сброс окна (B не трогать). */
static void msadc_data_watchdog(uint32_t now)
{
    spi_comm_stats_t st;
    uint32_t dt;
    uint32_t expected;
    int64_t diff;

    dt = now - msadc_wd_due;
    msadc_wd_due = now;

    spi_comm_get_stats(&st);
    if (msadc_wd_armed == 0U) {
        msadc_wd_accepted_last = st.accepted;
        if (st.accepted != 0UL) {
            msadc_wd_armed = 1U;
        }
        return;
    }

    expected = (uint32_t)(((uint64_t)DECIMATION_FORS_RATE_HZ * (uint64_t)dt + 500ULL) / 1000ULL);
    diff = (int64_t)(st.accepted - msadc_wd_accepted_last) - (int64_t)expected;
    msadc_wd_accepted_last = st.accepted;

    if (diff > (int64_t)MSADC_WD_TOLERANCE || diff < -(int64_t)MSADC_WD_TOLERANCE) {
        msadc_wd_miss++;
        if (msadc_wd_miss >= 2U) {
            msadc_wd_miss = 0U;
            msadc_wd_events++;
            spi_comm_request(SPI_COMM_REQ_STATUS);
            decimation_reset_window();
        }
    } else {
        msadc_wd_miss = 0U;
    }
}

static void msadc_print_decimation(void)
{
    decimation_status_t st;
    char line[128];
    int len;

    decimation_get_status(&st);
    len = snprintf(line, sizeof(line),
                   "DEC N=%u W=%lums U=%lduV B=%ldmcd SIG=%ldmcd K=%ldnV CAL=%u\r\n",
                   (unsigned)st.n, (unsigned long)decimation_window_ms(),
                   (long)(st.u_out * 1.0e6), (long)(st.b * 1000.0),
                   (long)(st.sigma_z * 1000.0), (long)(st.k * 1.0e9),
                   (unsigned)st.cal_valid);
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

static void msadc_print_watchdog(void)
{
    decimation_status_t st;
    char line[128];
    int len;

    decimation_get_status(&st);
    len = snprintf(line, sizeof(line),
                   "WD ev=%lu wins=%lu ovr=%lu rst=%lu azd=%lu err=%lu\r\n",
                   (unsigned long)msadc_wd_events, (unsigned long)st.windows_done,
                   (unsigned long)st.ring_overruns, (unsigned long)st.window_resets,
                   (unsigned long)st.az_discarded, (unsigned long)st.errors);
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

static void msadc_print_window(const decimation_status_t *st)
{
    char line[64];
    int len;

    len = snprintf(line, sizeof(line), "W N=%u U=%lduV\r\n",
                   (unsigned)st->n, (long)(st->u_out * 1.0e6));
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

static void msadc_print_auto_zero(const decimation_status_t *st)
{
    char line[128];
    int len;

    len = snprintf(line, sizeof(line),
                   "AZ k=%lu z=%ldmcd B=%ldmcd SIG=%ldmcd\r\n",
                   (unsigned long)st->az_count, (long)(st->z_last * 1000.0),
                   (long)(st->b * 1000.0), (long)(st->sigma_z * 1000.0));
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

static void msadc_print_ref_check(const decimation_status_t *st)
{
    char line[128];
    int len;

    len = snprintf(line, sizeof(line),
                   "REF k=%lu Vcal=%ldmV Kmeas=%ldnV ok=%u\r\n",
                   (unsigned long)st->ref_count, (long)(st->v_cal * 1.0e3),
                   (long)(st->k_meas * 1.0e9), (unsigned)st->ref_ok);
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

static const char *msadc_cal_source_name(cal_source_t src)
{
    if (src == CAL_SRC_BKPRAM) {
        return "BKPRAM";
    }
    if (src == CAL_SRC_FLASH) {
        return "FLASH";
    }
    return "NONE";
}

static void msadc_print_cal_restore(cal_source_t src, const cal_record_t *rec, uint8_t valid)
{
    char line[128];
    int len;

    len = snprintf(line, sizeof(line),
                   "CAL src=%s seq=%lu B=%ldmcd K=%ldnV SIG=%ldmcd fl=%lX valid=%u\r\n",
                   msadc_cal_source_name(src), (unsigned long)rec->seq,
                   (long)(rec->b * 1000.0), (long)(rec->k * 1.0e9),
                   (long)(rec->sigma_z * 1000.0), (unsigned long)rec->flags,
                   (unsigned)valid);
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

static void msadc_print_calstore(void)
{
    cal_store_stats_t cs;
    char line[128];
    int len;

    cal_store_get_stats(&cs);
    len = snprintf(line, sizeof(line),
                   "CAL seq=%lu nxt=%lu src=%s bkp=%lu fer=%lu fwr=%lu ferr=%lu ber=%lu bad=%lu\r\n",
                   (unsigned long)cs.last_seq, (unsigned long)cs.next_slot,
                   msadc_cal_source_name(cs.source), (unsigned long)cs.bkp_writes,
                   (unsigned long)cs.flash_erases, (unsigned long)cs.flash_writes,
                   (unsigned long)cs.flash_errors, (unsigned long)cs.bkp_errors,
                   (unsigned long)cs.bad_records);
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

/* UI ST7735 (Шаг 2.5a): полный перерисов текста раз в MSADC_UI_PERIOD_MS,
   строки кадра выгружаются ступенчато (st7735_flush_step) каждым проходом
   главного цикла. Форматирование — только целыми ("%f" в newlib-nano недоступен). */
#define MSADC_UI_PERIOD_MS 250U

/* Крупное U_out: |U| >= 1 В -> "I.FFF" (единица "V"), иначе "I.F" в мВ ("mV") */
static void msadc_fmt_value(double u, char *out, uint32_t n, const char **unit)
{
    double au = fabs(u);
    long ip;
    long fp;

    if (au >= 1.0) {
        long mv1000 = lround(u * 1000.0);
        ip = mv1000 / 1000;
        fp = mv1000 % 1000;
        if (fp < 0L) {
            fp = -fp;
        }
        snprintf(out, n, "%ld.%03ld", ip, fp);
        *unit = "V";
    } else {
        long mv10 = lround(u * 10000.0);
        ip = mv10 / 10;
        fp = mv10 % 10;
        if (fp < 0L) {
            fp = -fp;
        }
        snprintf(out, n, "%ld.%ld", ip, fp);
        *unit = "mV";
    }
}

static void msadc_ui_draw(const decimation_status_t *st, const spi_comm_stats_t *f)
{
    char line[40];
    char value[24];
    const char *unit;
    const char *mode;
    uint8_t scale = 3U;
    uint16_t x;
    uint16_t len;

    /* Строка статуса: N, режим/состояние, CAL, SATURATION_FAULT */
    mode = (st->az_active != 0U) ? "AZ" : ((st->ref_active != 0U) ? "REF" : "WIN");
    snprintf(line, sizeof(line), "N=%u %s %s%s",
             (unsigned)st->n, mode,
             (st->cal_valid != 0U) ? "CAL" : "---",
             ((f->status_byte & SPI_COMM_STATUS_SAT_FAULT) != 0U) ? " FLT" : "");
    st7735_text(1U, 1U, line, 1U,
                ((f->status_byte & SPI_COMM_STATUS_SAT_FAULT) != 0U) ? ST7735_RED : ST7735_WHITE,
                ST7735_BLACK);

    /* Крупное текущее U_out (автовыбор мВ/В) + единица под ним */
    msadc_fmt_value(st->u_out, value, sizeof(value), &unit);
    len = (uint16_t)strlen(value);
    if (len > 7U) {
        scale = 2U;
    }
    x = (uint16_t)((ST7735_WIDTH + 1U - (uint32_t)len * 6U * scale) / 2U);
    st7735_text(x, 20U, value, scale,
                (st->az_active != 0U) ? ST7735_CYAN
                : ((st->ref_active != 0U) ? ST7735_YELLOW : ST7735_WHITE),
                ST7735_BLACK);
    len = (uint16_t)strlen(unit);
    x = (uint16_t)((ST7735_WIDTH + 1U - (uint32_t)len * 12U) / 2U);
    st7735_text(x, 44U, unit, 2U, ST7735_WHITE, ST7735_BLACK);

    /* Параметры: B (код), K (мкВ/код), sigma_z (DIAG K: EDGES-биты DIAG-байта) */
    {
        long b10 = lround(st->b * 10.0);
        long k10 = lround(st->k * 1.0e7);
        long s10 = lround(st->sigma_z * 10.0);
        long bf = b10 % 10;
        long kf = k10 % 10;
        long sf = s10 % 10;

        if (bf < 0L) {
            bf = -bf;
        }
        if (kf < 0L) {
            kf = -kf;
        }
        if (sf < 0L) {
            sf = -sf;
        }
        snprintf(line, sizeof(line), "B=%ld.%ldc", b10 / 10, bf);
        st7735_text(1U, 64U, line, 1U, ST7735_WHITE, ST7735_BLACK);
        snprintf(line, sizeof(line), "K=%ld.%lduV", k10 / 10, kf);
        st7735_text(1U, 76U, line, 1U, ST7735_WHITE, ST7735_BLACK);
        snprintf(line, sizeof(line), "S=%ld.%ldc", s10 / 10, sf);
        st7735_text(1U, 88U, line, 1U, ST7735_WHITE, ST7735_BLACK);
    }
    snprintf(line, sizeof(line), "DG=%02lX ST=%02lX",
             (unsigned long)f->diag_byte, (unsigned long)f->status_byte);
    st7735_text(1U, 100U, line, 1U, ST7735_WHITE, ST7735_BLACK);
    snprintf(line, sizeof(line), "E:%lu/%lu/%lu",
             (unsigned long)st7735_errors(), (unsigned long)iwdg_errors(),
             (unsigned long)st7735_cfg_retries());
    st7735_text(1U, 112U, line, 1U, ST7735_WHITE, ST7735_BLACK);
}

/* Короткое нажатие PC13 (< 2 с) = запуск Auto-Zero (проверка на столе) */
static void msadc_key_scan(uint32_t now)
{
    uint8_t raw = (HAL_GPIO_ReadPin(MSADC_KEY_PORT, MSADC_KEY_PIN) == GPIO_PIN_SET) ? 1U : 0U;

    if (raw != msadc_key_raw) {
        msadc_key_raw = raw;
        msadc_key_change_ms = now;
    }

    if (msadc_key_state == 0U) {
        if (raw == 1U && (now - msadc_key_change_ms) >= MSADC_KEY_DEBOUNCE_MS) {
            msadc_key_state = 1U;
            msadc_key_press_ms = msadc_key_change_ms;
        }
        return;
    }

    if (raw == 0U && (now - msadc_key_change_ms) >= MSADC_KEY_DEBOUNCE_MS) {
        msadc_key_state = 0U;
        if ((msadc_key_change_ms - msadc_key_press_ms) >= MSADC_KEY_LONG_MS) {
            /* калибровка в номинал + запись CAL_FLAG_CLEARED в зеркало и журнал,
               затем немедленный Auto-Zero (docs/04 5: длинное нажатие = сброс) */
            decimation_reset_calibration();
            msadc_uart_write(cal_store_clear() == 0U ? "CAL cleared\r\n" : "CAL clear ERR\r\n");
            if (decimation_start_auto_zero() == 0U) {
                msadc_uart_write("AZ start\r\n");
            } else {
                msadc_uart_write("AZ busy\r\n");
            }
        } else if (decimation_start_auto_zero() == 0U) {
            msadc_uart_write("AZ start\r\n");
        } else {
            msadc_uart_write("AZ busy\r\n");
        }
    }
}

int main(void)
{
    uint32_t led_due;
    uint32_t report_due;
    uint32_t ui_due;
    uint32_t now;
    cal_source_t cal_src;
    cal_record_t rec;
    uint8_t cal_valid;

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

    decimation_init();

    cal_src = (cal_source_t)cal_store_init();
    cal_valid = 0U;
    if (cal_store_load(&rec) != 0U && cal_store_is_valid() != 0U) {
        cal_valid = 1U;
        decimation_apply_calibration(rec.b, rec.k, rec.sigma_z, 1U,
                                     (rec.flags & CAL_FLAG_REF_OK) != 0U ? 1U : 0U);
    }
    msadc_print_cal_restore(cal_src, &rec, cal_valid);

    /* Аппаратный сторож — до блокирующих инициализаций: отказ дисплея после
       запуска IWDG уходит в сброс, а не в вечный висяк Error_Handler();
       задержки st7735_init() (<500 мс между сегментами) кормят сторож из
       самого модуля (iwdg_refresh в st7735.c) */
    if (iwdg_init() != 0U) {
        Error_Handler();
    }

    /* Дисплей: блокирующая инициализация INITR_GREENTAB (~0.9 с вместе с
       SWRESET/SLPOUT-задержками) с подкормкой IWDG на каждой задержке;
       пины PE10..PE14 настраивает сам st7735_init(); чёрный кадр выгрузится
       ступенчато в первые проходы цикла */
    if (st7735_init() != 0U) {
        Error_Handler();
    }

    now = HAL_GetTick();
    led_due = now;
    report_due = now;
    ui_due = now;
    msadc_wd_due = now;
    msadc_key_change_ms = now;
    msadc_window_print_ms = now;

    while (1) {
        decimation_status_t st;

        now = HAL_GetTick();

        decimation_run();
        decimation_get_status(&st);

        if (st.az_count != msadc_ev_az) {
            msadc_ev_az = st.az_count;
            msadc_print_auto_zero(&st);
        }
        if (st.ref_count != msadc_ev_ref) {
            msadc_ev_ref = st.ref_count;
            msadc_print_ref_check(&st);
        }
        if (st.windows_done != msadc_ev_windows) {
            msadc_ev_windows = st.windows_done;
            if ((now - msadc_window_print_ms) >= MSADC_REPORT_WINDOW_MS) {
                msadc_window_print_ms = now;
                msadc_print_window(&st);
            }
        }

        if ((now - msadc_wd_due) >= MSADC_WD_PERIOD_MS) {
            msadc_data_watchdog(now);
        }

        if ((now - report_due) >= MSADC_REPORT_MS) {
            report_due = now;
            msadc_print_decimation();
            msadc_print_watchdog();
            msadc_print_calstore();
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

        msadc_key_scan(now);

        if ((now - ui_due) >= MSADC_UI_PERIOD_MS) {
            spi_comm_stats_t f;

            ui_due = now;
            spi_comm_get_stats(&f);
            msadc_ui_draw(&st, &f);
        }
        st7735_flush_step();
        iwdg_refresh();
    }
}
