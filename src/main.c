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

#include "relays.h"

#include "keypad.h"

#include "autocal.h"

#include "ui.h"

/* Реле авто-нуля/калибровки на гребёнке PE7/PE8/PE9 управляет модуль src/relays.c
   (PE9 = AD6/DA3 вход, PE7 = AD7/DA4 ноль, PE8 = AD8/DA9 опора; LOW = замкнуто). */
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

/* Общий буфер форматирования отладочных строк (главный цикл однопоточный) */
static char msadc_line[96];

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

    /* Реле DA3/DA4/DA9 (PE9/PE7/PE8) настраивает модуль relays: PE9 = LOW сразу,
       PE7/PE8 = HIGH до перевода в Output (src/relays.c) */
    if (relays_init() != 0U) {
        Error_Handler();
    }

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

/* Диагностика BUG-3 (Шаг 2.5e): отчёт обработчиков faults. Штатно векторы
   HardFault/MemManage/BusFault/UsageFault указывают на Default_Handler (вечный цикл,
   0x080091e4 в firmware.map), поэтому сбой на шине выглядит просто как «пропал
   телеметрия» и заканчивается сбросом IWDG. Здесь — печатается HFSR/CFSR/MMAR/BFAR,
   после чего цикл сохраняется (возврат кfaulting-инструкции повторил бы fault). */
static void msadc_fault_report(const char *name)
{
    char line[112];
    int len;

    len = snprintf(line, sizeof(line),
                   "FAULT %s HFSR=%lX CFSR=%lX MMAR=%lX BFAR=%lX\r\n",
                   name, (unsigned long)SCB->HFSR, (unsigned long)SCB->CFSR,
                   (unsigned long)SCB->MMFAR, (unsigned long)SCB->BFAR);
    if (len >= 0) {
        msadc_uart_write(line);
    }
    msadc_init_error++;
    while (1) {
    }
}

void HardFault_Handler(void)
{
    msadc_fault_report("HARD");
}

void MemManage_Handler(void)
{
    msadc_fault_report("MEM");
}

void BusFault_Handler(void)
{
    msadc_fault_report("BUS");
}

void UsageFault_Handler(void)
{
    msadc_fault_report("USE");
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
                   (unsigned long)st.settled_discarded, (unsigned long)st.errors);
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
                   "REF q=%u N=%lu Vcal=%luuV Kmeas=%ldnV ok=%u\r\n",
                   (unsigned)st->ref_quick,
                   (unsigned long)((st->ref_quick != 0U) ? DECIMATION_REF_QUICK_N
                                                        : DECIMATION_REF_N),
                   (unsigned long)st->v_cal_uv, (long)(st->k_meas * 1.0e9),
                   (unsigned)st->ref_ok);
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

/* Диагностика BUG-3: этап записи журнала + снимок FLASH->SR2 + тик HAL. По последней
   строке CAL stg= видно, на каком этапе главный цикл не вернулся к отчёту */
static void msadc_cal_trace(uint32_t stage, uint32_t sr2, uint32_t ms)
{
    int len;

    len = snprintf(msadc_line, sizeof(msadc_line), "CAL stg=%lu sr2=%lX t=%lums\r\n",
                   (unsigned long)stage, (unsigned long)sr2, (unsigned long)ms);
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(msadc_line);
}

static void msadc_print_calstore(void)
{
    cal_store_stats_t cs;
    char line[128];
    int len;

    cal_store_get_stats(&cs);
    len = snprintf(line, sizeof(line),
                   "CAL seq=%lu nxt=%lu src=%s bkp=%lu fer=%lu fwr=%lu ferr=%lu ber=%lu bad=%lu"
                   " ep=%lu eto=%lu er=%lum lw=%lum pg=%lum pto=%lu\r\n",
                   (unsigned long)cs.last_seq, (unsigned long)cs.next_slot,
                   msadc_cal_source_name(cs.source), (unsigned long)cs.bkp_writes,
                   (unsigned long)cs.flash_erases, (unsigned long)cs.flash_writes,
                   (unsigned long)cs.flash_errors, (unsigned long)cs.bkp_errors,
                   (unsigned long)cs.bad_records, (unsigned long)cs.erase_pending,
                   (unsigned long)cs.erase_timeouts, (unsigned long)cs.last_erase_ms,
                   (unsigned long)cs.last_wait_ms, (unsigned long)cs.last_prog_ms,
                   (unsigned long)cs.program_timeouts);
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(line);
}

/* Реле, автокалибровка и UI (Шаг 2.5b): уровни реле и запрос FSM, действующее V_cal
   (мкВ) и V_cal_eff после делителя R17/Rc, план автокалибровки, счётчики клавиатуры
   и UI. Каждая строка короче 128 символов — один HAL_UART_Transmit на строку. */
static void msadc_print_calctl(uint32_t now)
{
    decimation_status_t st;
    long eff_v1000; /* V_cal_eff, милливольты: печатается как "I.FFF V" */
    long eff_abs;
    int len;

    decimation_get_status(&st);
    eff_v1000 = lround(decimation_v_cal_eff() * 1000.0);
    eff_abs = (eff_v1000 < 0L) ? -eff_v1000 : eff_v1000;

    len = snprintf(msadc_line, sizeof(msadc_line),
                   "CALCTL vcal=%luuV eff=%ld.%03ldV rly=%u req=%u sw=%lums tr=%lu ab=%lu rerr=%lu lv=%lu\r\n",
                   (unsigned long)decimation_v_cal_uv(), eff_v1000 / 1000, eff_abs % 1000,
                   (unsigned)relays_levels(), (unsigned)relays_requested(),
                   (unsigned long)relays_switch_ms(), (unsigned long)relays_transitions(),
                   (unsigned long)st.break_aborts, (unsigned long)relays_errors(),
                   (unsigned long)relays_lock_violations());
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(msadc_line);

    len = snprintf(msadc_line, sizeof(msadc_line),
                   "AUTO on=%u warm=%u left=%lus azin=%lu refin=%lu azT=%lu refT=%lu skip=%lu\r\n",
                   (unsigned)autocal_enabled(), (unsigned)autocal_warmup(),
                   (unsigned long)(autocal_warmup_remain_ms(now) / 1000UL),
                   (unsigned long)autocal_az_due_ms(now), (unsigned long)autocal_ref_due_ms(now),
                   (unsigned long)autocal_az_triggers(), (unsigned long)autocal_ref_triggers(),
                   (unsigned long)autocal_skipped());
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(msadc_line);

    len = snprintf(msadc_line, sizeof(msadc_line),
                   "UI keys=%lu amb=%lu kerr=%lu ign=%lu menu=%u vref=%u disc=%lu err=%lu/%lu/%lu\r\n",
                   (unsigned long)keypad_events(), (unsigned long)keypad_ambiguous(),
                   (unsigned long)keypad_errors(), (unsigned long)ui_ignored_keys(),
                   (unsigned)ui_menu_open(), (unsigned)ui_vref_edit(),
                   (unsigned long)st.settled_discarded, (unsigned long)st7735_errors(),
                   (unsigned long)iwdg_errors(), (unsigned long)st7735_cfg_retries());
    if (len < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(msadc_line);
}

/* UI ST7735 (Шаг 2.5a/2.5b): перерисовка кадра раз в MSADC_UI_PERIOD_MS модулем
   src/ui.c (альбом 160x128, бейджи, крупное U_out, параметры в 2 колонки, меню);
   строки кадра выгружаются ступенчато st7735_flush_step() каждым проходом цикла. */
#define MSADC_UI_PERIOD_MS 250U

/* Клавиатура 4x4 (Шаг 2.5b): события -> ui_key() -> команды главного цикла */
static void msadc_start_auto_zero(void)
{
    if (decimation_start_auto_zero(true) == 0U) {
        msadc_uart_write("AZ start\r\n");
    } else {
        msadc_uart_write("AZ busy\r\n");
    }
}

static void msadc_clear_calibration(void)
{
    cal_store_stats_t cs;
    uint8_t ok;

    /* калибровка в номинал + CAL_FLAG_CLEARED в зеркало и журнал, затем Auto-Zero
       (docs/04 5: сброс калибровки требует немедленного замера нуля).
       t — полная длительность cal_store_clear(), er — стирания Sector7 (0, если
       стирания не было): по ним видно, не ушёл ли главный цикл в длинную операцию */
    decimation_reset_calibration();
    ok = cal_store_clear();
    cal_store_get_stats(&cs);

    if (snprintf(msadc_line, sizeof(msadc_line),
                 "CAL %s t=%lums er=%lums pg=%lums ep=%lu eto=%lu\r\n",
                 (ok == 0U) ? "cleared" : "clear ERR",
                 (unsigned long)cs.last_clear_ms, (unsigned long)cs.last_erase_ms,
                 (unsigned long)cs.last_prog_ms,
                 (unsigned long)cs.erase_pending, (unsigned long)cs.erase_timeouts) < 0) {
        Error_Handler();
        return;
    }
    msadc_uart_write(msadc_line);
    msadc_start_auto_zero();
}

static void msadc_handle_cmd(ui_cmd_t cmd)
{
    decimation_status_t st;

    if (cmd == UI_CMD_NONE) {
        return;
    }

    switch (cmd) {
    case UI_CMD_WINDOW_NEXT: {
        decimation_window_t w = decimation_get_window();

        w = (decimation_window_t)(((uint32_t)w + 1U) % (uint32_t)DEC_WINDOW_COUNT);
        if (decimation_set_window(w) != 0U) {
            msadc_uart_write("N set ERR\r\n");
            break;
        }
        snprintf(msadc_line, sizeof(msadc_line), "N set %u (%lums)\r\n",
                 (unsigned)decimation_window_periods(),
                 (unsigned long)decimation_window_ms());
        msadc_uart_write(msadc_line);
        break;
    }
    case UI_CMD_AUTOCAL_TOGGLE:
        autocal_set_enabled((uint8_t)(autocal_enabled() ^ 1U));
        msadc_uart_write((autocal_enabled() != 0U) ? "AUTO CAL ON\r\n" : "AUTO CAL OFF\r\n");
        break;
    case UI_CMD_AUTO_ZERO:
        msadc_start_auto_zero();
        break;
    case UI_CMD_REF_CHECK:
        decimation_get_status(&st);
        snprintf(msadc_line, sizeof(msadc_line), "REF start vcal=%luuV B=%s\r\n",
                 (unsigned long)decimation_v_cal_uv(),
                 (st.cal_valid != 0U) ? "set" : "unset");
        msadc_uart_write(msadc_line);
        if (decimation_start_ref_check() != 0U) {
            msadc_uart_write("REF busy/no-B\r\n");
        }
        break;
    case UI_CMD_VREF_SAVE: {
        long eff_mv;
        long eff_abs;

        if (decimation_set_v_cal_uv(ui_vref_uv()) != 0U) {
            msadc_uart_write("VREF bad\r\n");
            break;
        }
        if (decimation_save_calibration() != 0U) {
            msadc_uart_write("VREF save ERR\r\n");
            break;
        }
        eff_mv = lround(decimation_v_cal_eff() * 1000.0);
        eff_abs = (eff_mv < 0L) ? -eff_mv : eff_mv;
        snprintf(msadc_line, sizeof(msadc_line), "VREF saved %luuV eff=%ld.%03ldV\r\n",
                 (unsigned long)decimation_v_cal_uv(), eff_mv / 1000, eff_abs % 1000);
        msadc_uart_write(msadc_line);
        break;
    }
    case UI_CMD_CAL_CLEAR:
        msadc_clear_calibration();
        break;
    default:
        msadc_uart_write("UI cmd ??\r\n");
        break;
    }
}

static void msadc_key_scan(uint32_t now)
{
    keypad_event_t ev;
    ui_cmd_t cmd;

    keypad_scan(now);

    /* Сырые row/col каждого нажатия — диагностика распиновки шлейфа клавиатуры */
    while (keypad_pop_event(&ev) == 1U) {
        snprintf(msadc_line, sizeof(msadc_line), "KEY r=%u c=%u ch='%c'\r\n", (unsigned)ev.row,
                 (unsigned)ev.col, ev.ch);
        msadc_uart_write(msadc_line);

        cmd = ui_key(ev.ch);
        snprintf(msadc_line, sizeof(msadc_line), "UI key='%c' cmd=%u menu=%u vref=%u\r\n", ev.ch,
                 (unsigned)cmd, (unsigned)ui_menu_open(), (unsigned)ui_vref_edit());
        msadc_uart_write(msadc_line);
        msadc_handle_cmd(cmd);
    }
}

/* Кнопка платы PC13: короткое (< 2 с) = Auto-Zero, длинное = сброс калибровки */
static void msadc_pc13_scan(uint32_t now)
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
            msadc_clear_calibration();
        } else {
            msadc_start_auto_zero();
        }
    }
}

static void msadc_ui_refresh(const decimation_status_t *st, const spi_comm_stats_t *f,
                             uint32_t now)
{
    ui_input_t in;
    ui_err_t err;
    cal_store_stats_t cs;

    err.lcd = st7735_errors();
    err.lcd_cfg = st7735_cfg_retries();
    err.iwdg = iwdg_errors();
    err.key = keypad_errors() + keypad_ambiguous();
    err.relay = relays_errors();
    err.auto_skip = autocal_skipped();

    cal_store_get_stats(&cs);

    in.dec = st;
    in.spi = f;
    in.err = &err;
    in.cal_seq = cs.last_seq;
    in.relay_levels = relays_levels();
    in.auto_on = autocal_enabled();
    in.warmup = autocal_warmup();
    in.az_due_ms = autocal_az_due_ms(now);
    in.ref_due_ms = autocal_ref_due_ms(now);

    ui_draw(&in);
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

    /* Диагностика BUG-3: MemManage/BusFault/UsageFault вместо эскалации в HardFault,
       чтобы BFAR/MMAR показали адрес проблемного обращения */
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk |
                   SCB_SHCSR_USGFAULTENA_Msk;

    if (spi_comm_init() != 0UL) {
        Error_Handler();
    }

    decimation_init();

    cal_src = (cal_source_t)cal_store_init();
    cal_store_set_trace(msadc_cal_trace);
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

    /* Клавиатура 4x4 и UI: ui_init() читает действующий v_cal_uv из cal_store,
       поэтому идёт после cal_store_init(); autocal_init() — после st7735_init(),
       чтобы блокирующая инициализация дисплея не входила в окно плановых запусков */
    if (keypad_init() != 0U) {
        Error_Handler();
    }
    ui_init();

    now = HAL_GetTick();
    autocal_init(now);
    led_due = now;
    report_due = now;
    ui_due = now;
    msadc_wd_due = now;
    msadc_key_change_ms = now;
    msadc_window_print_ms = now;

    while (1) {
        decimation_status_t st;

        now = HAL_GetTick();

        relays_run();
        autocal_run(now);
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
            msadc_print_calctl(now);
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
        msadc_pc13_scan(now);

        if ((now - ui_due) >= MSADC_UI_PERIOD_MS) {
            spi_comm_stats_t f;

            ui_due = now;
            spi_comm_get_stats(&f);
            msadc_ui_refresh(&st, &f, now);
        }
        st7735_flush_step();
        iwdg_refresh();
    }
}
