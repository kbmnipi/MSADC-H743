/*
 * decimation.c — Шаг 2.4a: децимация (окно N периодов), Auto-Zero (M = 80), REF-CHECK.
 *
 * Канон: docs/02_MATHEMATICAL_MODEL.md 1.4, 2.1, 2.2; docs/04_MCU_ARCHITECTURE.md 2, 4-6;
 * docs/01_SYSTEM_STRATEGY.md 5-7.
 *
 * Формулы (docs/02 1.4, docs/04 4-5):
 *   C_avg_N = sum_N / N                       (sum_N — точная int64 сумма C[k])
 *   U_out   = (C_avg_N - B) * K               (B — базовая линия, K — В/код)
 *   M = 80                                    (Auto-Zero: 100 мс @ 800 Гц, давит 50 и 60 Гц)
 *   B += (z_k - B) / 20                       (EMA; первый запуск задаёт B = z_0)
 *   W = N / FORS_RATE                         (FORS_RATE = DECIMATION_FORS_RATE_HZ = 800)
 *   sigma_z = sqrt(var(z_k)),  K = V_cal / (C_avg_ref - B)
 *
 * Модуль вызывается только из главного цикла: ISR здесь нет, SPI1 не трогается,
 * отсчёты потребляются из кольца spi_comm (DTCM) собственным индексом s_tail.
 * Состояние — одна структура s_state и служебные переменные в .dtcm_bss (docs/04 п.2):
 * секция обнуляется main.c (msadc_dtcm_init) до вызова decimation_init().
 */
#include "decimation.h"

#include "cal_store.h"

#include "spi_comm.h"

#include "stm32h7xx_hal.h"

#include <math.h>
#include <string.h>

/* Линия авто-нуля AD7 = PE7 (docs/HARDWARE_CONNECTIONS 3): LOW = оптореле DA4
   замкнуто (вход 1—1′ на «мекку»). Пин уже настроен как output в main.c
   (MX_GPIO_Init, заранее HIGH), здесь только управление. */
#define DECIMATION_AD7_PORT GPIOE
#define DECIMATION_AD7_PIN  GPIO_PIN_7

/* Линейный код окна в периодах (канон: docs/02 2.2) */
static const uint16_t s_n_table[DEC_WINDOW_COUNT] = {32U, 80U, 256U, 320U};

typedef struct {
    decimation_window_t mode;   /* текущий режим (n = s_n_table[mode]) */
    decimation_window_t prev_mode; /* режим, восстановленный после REF-CHECK */
    uint16_t n;                 /* текущее окно N в периодах */
    uint16_t filled;            /* отсчётов накоплено в текущем окне */
    uint32_t windows_done;
    int64_t sum_n;              /* точная сумма C[k] текущего окна */
    double c_avg;
    double u_out;
    double b;
    double k;
    double sigma_z;
    double z_last;
    double v_cal;
    double k_meas;
    uint8_t cal_valid;
    uint8_t ref_ok;
    uint8_t az_active;
    uint8_t ref_active;
    decimation_phase_t phase;
    uint32_t az_count;
    uint32_t ref_count;
    uint16_t ref_windows;
    uint32_t ring_overruns;
    uint32_t window_resets;
    uint32_t az_discarded;
    uint32_t errors;
    int64_t az_sum;             /* сумма M отсчётов Auto-Zero */
    int64_t az_sq;              /* сумма квадратов M отсчётов Auto-Zero */
    uint16_t az_filled;
    double ref_sum;             /* сумма C_avg_N окон текущего REF-CHECK */
} decimation_state_t;

static decimation_state_t s_state __attribute__((section(".dtcm_bss")));
static uint32_t s_tail __attribute__((section(".dtcm_bss")));
static uint32_t s_settle_t0 __attribute__((section(".dtcm_bss")));

static void finish_ref_check(void);
static void finish_auto_zero(void);

/* Потеря отсчётов делает averages REF-CHECK некорректными: калибровка отбрасывается
   (K не обновляется, ref_ok = 0, прежнее окно восстанавливается). */
static void invalidate_ref(void)
{
    if (s_state.ref_active == 0U) {
        return;
    }
    s_state.ref_active = 0U;
    s_state.ref_ok = 0U;
    s_state.ref_windows = 0U;
    s_state.ref_sum = 0.0;
    s_state.errors++;
    s_state.mode = s_state.prev_mode;
    s_state.n = s_n_table[s_state.mode];
}

static void reset_accum(void)
{
    if (s_state.az_active != 0U ||
        s_state.phase == DEC_PHASE_AZ_SETTLE ||
        s_state.phase == DEC_PHASE_AZ_SAMPLE) {
        /* Auto-Zero продолжается заново: M отсчётов собираются с начала */
        s_state.az_sum = 0;
        s_state.az_sq = 0;
        s_state.az_filled = 0U;
    } else {
        s_state.sum_n = 0;
        s_state.filled = 0U;
        invalidate_ref();
    }
    s_state.window_resets++;
}

/* Флаги записи калибровки для cal_store (Шаг 2.4b) */
static uint32_t cal_flags(void)
{
    uint32_t flags = 0U;

    if (s_state.cal_valid != 0U) {
        flags |= CAL_FLAG_CAL_VALID;
        if (s_state.ref_ok != 0U) {
            flags |= CAL_FLAG_REF_OK;
        }
    } else {
        flags |= CAL_FLAG_CLEARED;
    }
    return flags;
}

/* Окно завершено: N отсчётов -> C_avg_N и U_out; следующее окно начинается непрерывно. */
static void finish_window(void)
{
    double c_avg = (double)s_state.sum_n / (double)s_state.n;

    s_state.c_avg = c_avg;
    s_state.u_out = (c_avg - s_state.b) * s_state.k;
    s_state.windows_done++;
    s_state.sum_n = 0;
    s_state.filled = 0;

    if (s_state.ref_active) {
        s_state.ref_sum += c_avg;
        s_state.ref_windows++;
        if (s_state.ref_windows >= DECIMATION_REF_WINDOWS) {
            finish_ref_check();
        }
    }
}

/* K = V_cal / (C_avg_ref - B); принимается только в допуске +/-2 % от номинала. */
static void finish_ref_check(void)
{
    double denom = s_state.ref_sum / (double)DECIMATION_REF_WINDOWS - s_state.b;

    if ((denom < 0.0 ? -denom : denom) < 1.0e-6) {
        s_state.ref_ok = 0U;
        s_state.errors++; /* знаменатель вырожден (V_cal близок к B): K не обновлять */
    } else {
        double k_meas = s_state.v_cal / denom;

        s_state.k_meas = k_meas;
        s_state.ref_ok = (fabs(k_meas - DECIMATION_K_NOM) <=
                          DECIMATION_REF_TOLERANCE * DECIMATION_K_NOM) ? 1U : 0U;
        if (s_state.ref_ok == 1U) {
            s_state.k = k_meas;
        }
    }

    s_state.ref_count++;
    s_state.ref_active = 0U;
    s_state.ref_windows = 0U;
    s_state.ref_sum = 0.0;

    /* восстановление окна, сохранённого при запуске REF-CHECK */
    s_state.mode = s_state.prev_mode;
    s_state.n = s_n_table[s_state.mode];
    s_state.sum_n = 0;
    s_state.filled = 0;
    s_state.window_resets++;

    /* принятый K идёт в журнал Flash + зеркало BKPRAM; отклонённый — только в зеркало */
    if (s_state.ref_ok != 0U) {
        (void)cal_store_save_flash(s_state.b, s_state.k, s_state.sigma_z, cal_flags());
    } else {
        (void)cal_store_save_bkpram(s_state.b, s_state.k, s_state.sigma_z, cal_flags());
    }
}

/* z_k и СКО по M отсчётам; базовая линия — EMA (первый запуск задаёт B = z_0). */
static void finish_auto_zero(void)
{
    double z = (double)s_state.az_sum / (double)DECIMATION_AZ_M;
    double var = ((double)s_state.az_sq -
                  ((double)s_state.az_sum * (double)s_state.az_sum) / (double)DECIMATION_AZ_M)
                 / (double)(DECIMATION_AZ_M - 1U);

    s_state.sigma_z = (var > 0.0) ? sqrt(var) : 0.0;

    if (s_state.cal_valid == 0U) {
        s_state.b = z;
        s_state.cal_valid = 1U;
    } else {
        s_state.b += (z - s_state.b) / DECIMATION_AZ_EMA_DIVISOR;
    }

    s_state.z_last = z;
    s_state.az_count++;
    s_state.az_active = 0U;
    HAL_GPIO_WritePin(DECIMATION_AD7_PORT, DECIMATION_AD7_PIN, GPIO_PIN_SET);

    s_state.phase = DEC_PHASE_WINDOW;
    s_state.sum_n = 0;
    s_state.filled = 0;
    s_state.window_resets++;

    /* зеркало Backup SRAM: быстрое сохранение {B, K, sigma_z} после Auto-Zero */
    (void)cal_store_save_bkpram(s_state.b, s_state.k, s_state.sigma_z, cal_flags());
}

void decimation_init(void)
{
    memset(&s_state, 0, sizeof(s_state));

    /* старое содержимое кольца (до инициализации потребителя) не использовать */
    s_tail = spi_comm_ring_head();
    s_settle_t0 = 0U;

    s_state.mode = DEC_WINDOW_MID;
    s_state.prev_mode = DEC_WINDOW_MID;
    s_state.n = s_n_table[s_state.mode];
    s_state.k = DECIMATION_K_NOM;
    s_state.b = 0.0;
    s_state.cal_valid = 0U;
    s_state.ref_ok = 0U;
    s_state.az_active = 0U;
    s_state.ref_active = 0U;
    s_state.phase = DEC_PHASE_WINDOW;
    s_state.sigma_z = 0.0;
    s_state.u_out = 0.0;
    s_state.c_avg = 0.0;
    s_state.z_last = 0.0;
    s_state.k_meas = 0.0;
    s_state.v_cal = 0.0;

    /* DA4 разомкнут: вход не замкнут на «мекку» */
    HAL_GPIO_WritePin(DECIMATION_AD7_PORT, DECIMATION_AD7_PIN, GPIO_PIN_SET);
}

uint8_t decimation_set_window(decimation_window_t window)
{
    if ((uint32_t)window >= (uint32_t)DEC_WINDOW_COUNT) {
        s_state.errors++;
        return 1U;
    }

    if (s_n_table[window] != s_state.n) {
        s_state.window_resets++;
    }
    s_state.mode = window;
    s_state.n = s_n_table[window];
    s_state.sum_n = 0;
    s_state.filled = 0;

    return 0U;
}

decimation_window_t decimation_get_window(void)
{
    return s_state.mode;
}

uint16_t decimation_window_periods(void)
{
    return s_state.n;
}

uint32_t decimation_window_ms(void)
{
    return ((uint32_t)s_state.n * 1000U) / DECIMATION_FORS_RATE_HZ;
}

void decimation_reset_window(void)
{
    reset_accum();
}

void decimation_apply_calibration(double b, double k, double sigma_z,
                                  uint8_t cal_valid, uint8_t ref_ok)
{
    s_state.b = b;
    if (k > 0.0) {
        s_state.k = k;
    } else {
        s_state.k = DECIMATION_K_NOM;
        s_state.errors++;
    }
    s_state.sigma_z = sigma_z;
    s_state.cal_valid = (cal_valid != 0U) ? 1U : 0U;
    s_state.ref_ok = (ref_ok != 0U) ? 1U : 0U;
    reset_accum();
}

void decimation_reset_calibration(void)
{
    s_state.b = 0.0;
    s_state.k = DECIMATION_K_NOM;
    s_state.sigma_z = 0.0;
    s_state.cal_valid = 0U;
    s_state.ref_ok = 0U;
    reset_accum();
}

uint8_t decimation_start_auto_zero(void)
{
    if (s_state.az_active != 0U || s_state.ref_active != 0U) {
        s_state.errors++;
        return 1U;
    }

    s_state.az_active = 1U;
    s_state.sum_n = 0;
    s_state.filled = 0U;
    s_state.window_resets++;
    s_state.az_sum = 0;
    s_state.az_sq = 0;
    s_state.az_filled = 0U;

    HAL_GPIO_WritePin(DECIMATION_AD7_PORT, DECIMATION_AD7_PIN, GPIO_PIN_RESET);
    s_settle_t0 = HAL_GetTick();
    s_state.phase = DEC_PHASE_AZ_SETTLE;

    return 0U;
}

uint8_t decimation_start_ref_check(double v_cal)
{
    if (s_state.az_active != 0U || s_state.ref_active != 0U ||
        v_cal == 0.0 || s_state.cal_valid == 0U) {
        s_state.errors++;
        return 1U;
    }

    /* REF-CHECK всегда по N = 320 (docs/04 5), прежний режим восстанавливается позже */
    s_state.prev_mode = s_state.mode;
    s_state.mode = DEC_WINDOW_HIGHBOTH;
    s_state.n = DECIMATION_REF_N;
    s_state.sum_n = 0;
    s_state.filled = 0U;
    s_state.window_resets++;

    s_state.ref_sum = 0.0;
    s_state.ref_windows = 0U;
    s_state.ref_active = 1U;
    s_state.v_cal = v_cal;

    return 0U;
}

void decimation_run(void)
{
    uint32_t head = spi_comm_ring_head();
    int32_t c;

    /* отставание потребителя: кольцо перезаписано, накопление окна обнуляется,
       B и K не трогаются; обработка отсчётов этого вызова прекращена */
    if ((uint32_t)(head - s_tail) >= SPI_COMM_RING_SIZE) {
        s_tail = head;
        s_state.ring_overruns++;
        s_state.errors++;
        reset_accum();
        return;
    }

    if (s_state.phase == DEC_PHASE_AZ_SETTLE) {
        while (s_tail != head) {
            s_state.az_discarded++;
            s_tail++;
        }
        if ((HAL_GetTick() - s_settle_t0) >= DECIMATION_AZ_SETTLE_MS) {
            s_state.phase = DEC_PHASE_AZ_SAMPLE;
            s_state.az_sum = 0;
            s_state.az_sq = 0;
            s_state.az_filled = 0U;
        }
        /* отсчёты установления в этом вызове не накапливаются ни в M, ни в окне */
        return;
    }

    while (s_tail != head) {
        c = spi_comm_ring_at(s_tail);
        s_tail++;

        if (s_state.phase == DEC_PHASE_AZ_SAMPLE) {
            s_state.az_sum += (int64_t)c;
            s_state.az_sq += (int64_t)c * (int64_t)c;
            s_state.az_filled++;
            if (s_state.az_filled >= DECIMATION_AZ_M) {
                finish_auto_zero();
            }
        } else {
            s_state.sum_n += (int64_t)c;
            s_state.filled++;
            if (s_state.filled >= s_state.n) {
                finish_window();
            }
        }
    }
}

void decimation_get_status(decimation_status_t *out)
{
    if (out == NULL) {
        s_state.errors++;
        return;
    }

    out->n = s_state.n;
    out->filled = s_state.filled;
    out->windows_done = s_state.windows_done;
    out->sum_n = s_state.sum_n;
    out->c_avg = s_state.c_avg;
    out->u_out = s_state.u_out;
    out->b = s_state.b;
    out->k = s_state.k;
    out->sigma_z = s_state.sigma_z;
    out->z_last = s_state.z_last;
    out->v_cal = s_state.v_cal;
    out->k_meas = s_state.k_meas;
    out->cal_valid = s_state.cal_valid;
    out->ref_ok = s_state.ref_ok;
    out->az_active = s_state.az_active;
    out->ref_active = s_state.ref_active;
    out->phase = s_state.phase;
    out->az_count = s_state.az_count;
    out->ref_count = s_state.ref_count;
    out->ref_windows = s_state.ref_windows;
    out->ring_overruns = s_state.ring_overruns;
    out->window_resets = s_state.window_resets;
    out->az_discarded = s_state.az_discarded;
    out->errors = s_state.errors;
}
