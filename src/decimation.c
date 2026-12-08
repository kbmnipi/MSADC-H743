/*
 * decimation.c — Шаг 2.4 / 2.5b: децимация (окно N периодов), Auto-Zero (M = 80),
 * REF-CHECK (фоновый N = 80, ручной N = 320 x 4), FSM трёх реле аналоговой платы.
 *
 * Канон: docs/02_MATHEMATICAL_MODEL.md 1.4, 2.1, 2.2; docs/04_MCU_ARCHITECTURE.md 2, 4-6;
 * docs/01_SYSTEM_STRATEGY.md 5-7; docs/08_ANALOG_BOARD_MAP.md 1 (матрица реле).
 *
 * Формулы (docs/02 1.4, docs/04 4-5):
 *   C_avg_N = sum_n / N                       (sum_n — точная int64 сумма C[k])
 *   U_out   = (C_avg_N - B) * K               (B — базовая линия, K — В/код)
 *   M = 80                                    (Auto-Zero: 100 мс @ 800 Гц, давит 50 и 60 Гц)
 *   B = z_k                                   (ручной Auto-Zero: reset_ema = true)
 *   B += (z_k - B) / 20                       (фоновый autocal; первый запуск задаёт B = z_0)
 *   W = N / FORS_RATE                         (FORS_RATE = DECIMATION_FORS_RATE_HZ = 800)
 *   sigma_z = sqrt(var(z_k)),  K = V_cal_eff / (C_avg_ref - B)
 *   V_cal_eff = (v_cal_uv * 1e-6) * (75.0 / 76.0)   (R17 = 1.0000 кОм Vishay Z201T,
 *                                                     Rc = R39 = 75 кОм)
 *
 * РЕЛЕ (Шаг 2.5b). Пины DA3/DA4/DA9 принадлежат модулю relays.c; дециматор только
 * запрашивает целевой режим и ждёт relays_ready(). relays.c реализует
 * break-before-make: >= 15 мс все реле разомкнуты, затем замыкается единственное
 * целевое реле и >= 100 мс установления. Поэтому одновременно LOW может быть только
 * одно реле: в этом файле нет ни одного обращения к GPIOE.
 *
 * Фазы FSM:
 *   WINDOW     : накопление окна N (DA3 = LOW, штатное измерение)
 *   BREAK      : переход реле в break_target; все отсчёты отбрасываются
 *   AZ_SAMPLE  : M = 80 отсчётов нуля при DA4 = LOW
 *   REF_SAMPLE : окна N = 80 (фоновый) или 320 x 4 (ручной) при DA9 = LOW
 * Завершённая калибровка возвращается в измерение через BREAK (DA4/DA9 разомкнуты ->
 * DA3 замкнут -> установление), поэтому окно никогда не накапливается на переходных
 * отсчётах. Превышение DECIMATION_BREAK_TIMEOUT_MS прерывает калибровку (break_aborts).
 *
 * Экран: U_out обновляется только в finish_window() вне REF-CHECK — во время
 * Auto-Zero и REF-CHECK показание остаётся последним измеренным (без прочерков).
 *
 * Модуль вызывается только из главного цикла: ISR здесь нет, SPI1 не трогается,
 * отсчёты потребляются из кольца spi_comm (DTCM) собственным индексом s_tail.
 * Состояние — одна структура s_state в .dtcm_bss (docs/04 п.2): секция обнуляется
 * main.c (msadc_dtcm_init) до вызова decimation_init().
 */
#include "decimation.h"

#include "cal_store.h"

#include "relays.h"

#include "spi_comm.h"

#include "stm32h7xx_hal.h"

#include <math.h>
#include <string.h>

/* Линейный код окна в периодах (канон: docs/02 2.2) */
static const uint16_t s_n_table[DEC_WINDOW_COUNT] = {32U, 80U, 256U, 320U};

typedef struct {
    decimation_window_t mode;   /* режим пользователя (n = s_n_table[mode] вне калибровки) */
    uint16_t n;                 /* текущее окно N (на время REF-CHECK = ref_n) */
    uint16_t filled;            /* отсчётов накоплено в текущем окне */
    uint32_t windows_done;
    int64_t sum_n;              /* точная сумма C[k] текущего окна */
    double c_avg;
    double u_out;
    double b;
    double k;
    double sigma_z;
    double z_last;
    double v_cal;               /* V_cal_eff запущенного/завершённого REF-CHECK, В */
    uint32_t v_cal_uv;          /* U_ион до делителя, мкВ (снимок REF-CHECK) */
    double k_meas;
    uint8_t cal_valid;
    uint8_t ref_ok;
    uint8_t az_active;
    uint8_t az_reset_ema;     /* текущий Auto-Zero: ручной / прямой B = z_k */
    uint8_t ref_active;
    uint8_t ref_quick;
    uint16_t ref_target;        /* окон REF-CHECK до завершения (1 или 4) */
    uint16_t ref_n;             /* N текущего REF-CHECK (80 или 320) */
    relays_mode_t break_target; /* целевой режим реле в фазе BREAK */
    decimation_phase_t phase;
    uint32_t break_t0;          /* HAL_GetTick() на входе в BREAK */
    uint32_t az_count;
    uint32_t ref_count;
    uint16_t ref_windows;       /* завершённые окна текущего REF-CHECK */
    uint32_t ring_overruns;
    uint32_t window_resets;
    uint32_t settled_discarded; /* отсчёты, отброшенные в BREAK / установлении */
    uint32_t break_aborts;      /* калибровки, прерванные по таймауту перехода реле */
    uint32_t errors;
    int64_t az_sum;             /* сумма M отсчётов Auto-Zero */
    int64_t az_sq;              /* сумма квадратов M отсчётов Auto-Zero */
    uint16_t az_filled;
    double ref_sum;             /* сумма C_avg_N окон текущего REF-CHECK */
} decimation_state_t;

static decimation_state_t s_state __attribute__((section(".dtcm_bss")));
static uint32_t s_tail __attribute__((section(".dtcm_bss")));

static void finish_ref_check(void);
static void finish_auto_zero(void);
static void enter_break(relays_mode_t target);
static void resume_measure(void);

/* Флаги записи калибровки для cal_store */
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

/* Вход в BREAK: все реле разомкнутся (relays.c), накопление сбрасывается. */
static void enter_break(relays_mode_t target)
{
    if (relays_request(target) != 0U) {
        s_state.errors++;
    }
    s_state.break_target = target;
    s_state.break_t0 = HAL_GetTick();
    s_state.phase = DEC_PHASE_BREAK;
    s_state.sum_n = 0;
    s_state.filled = 0U;
    s_state.az_sum = 0;
    s_state.az_sq = 0;
    s_state.az_filled = 0U;
    s_state.window_resets++;
}

/* Возврат в штатное измерение (DA3 = LOW) через BREAK. */
static void resume_measure(void)
{
    s_state.n = s_n_table[s_state.mode];
    enter_break(RELAYS_MEASURE);
}

/* Прерывание калибровки: таймаут перехода реле или потеря отсчётов кольца.
   B и K не меняются; незавершённый REF-CHECK аннулируется. */
static void abort_calibration(const char *reason)
{
    (void)reason; /* метка причины: учитывается счётчиками, не текстом */

    if (s_state.ref_active != 0U) {
        s_state.ref_active = 0U;
        s_state.ref_ok = 0U;
        s_state.ref_windows = 0U;
        s_state.ref_sum = 0.0;
        /* ref_quick не трогается: он описывает род последнего ЗАВЕРШЁННОГО REF-CHECK */
    }
    s_state.az_active = 0U;
    s_state.az_reset_ema = 0U;
    s_state.errors++;
    s_state.break_aborts++;
    resume_measure();
}

/* Окно завершено: N отсчётов -> C_avg_N; следующее окно начинается непрерывно.
   U_out обновляется только вне REF-CHECK: во время калибровки экран держит
   последнее измеренное значение. */
static void finish_window(void)
{
    double c_avg = (double)s_state.sum_n / (double)s_state.n;

    s_state.c_avg = c_avg;
    s_state.windows_done++;
    s_state.sum_n = 0;
    s_state.filled = 0U;

    if (s_state.ref_active != 0U) {
        s_state.ref_sum += c_avg;
        s_state.ref_windows++;
        if (s_state.ref_windows >= s_state.ref_target) {
            finish_ref_check();
        }
    } else {
        s_state.u_out = (c_avg - s_state.b) * s_state.k;
    }
}

/* K = V_cal_eff / (C_avg_ref - B); знак K задаёт знаменатель: при CONT_OUT = ~comp_s
   рабочий полупериод даёт обратный знак счёта, поэтому K может быть отрицательным.
   В допуск +/-2 % попадает |K| против номинала, сам K принимается со своим знаком
   (Шаг 2.5d, WARN-1).
   Ручной REF-CHECK: принятый K -> журнал Flash + зеркало Backup SRAM.
   Фоновый REF-CHECK: только DTCM + зеркало Backup SRAM, без записей во Flash. */
static void finish_ref_check(void)
{
    double avg = s_state.ref_sum / (double)s_state.ref_target;
    double denom = avg - s_state.b;
    uint8_t quick = s_state.ref_quick;

    if ((denom < 0.0 ? -denom : denom) < 1.0e-6) {
        s_state.ref_ok = 0U;
        s_state.errors++; /* знаменатель вырожден (V_cal близок к B): K не обновлять */
    } else {
        double k_meas = s_state.v_cal / denom;
        double k_abs = (k_meas < 0.0) ? -k_meas : k_meas;

        s_state.k_meas = k_meas;
        s_state.ref_ok = (fabs(k_abs - DECIMATION_K_NOM) <=
                          DECIMATION_REF_TOLERANCE * DECIMATION_K_NOM) ? 1U : 0U;
        if (s_state.ref_ok == 1U) {
            s_state.k = k_meas; /* принят со знаком измеренного K */
        }
    }

    s_state.ref_count++;
    s_state.ref_active = 0U;
    /* ref_quick НЕ сбрасывается: он описывает род последнего завершённого
       REF-CHECK (его печатает отладочная строка REF и отчёт меню) */
    s_state.ref_windows = 0U;
    s_state.ref_sum = 0.0;

    if ((quick == 0U) && (s_state.ref_ok != 0U)) {
        (void)cal_store_save_flash(s_state.b, s_state.k, s_state.sigma_z, cal_flags());
    } else {
        (void)cal_store_save_bkpram(s_state.b, s_state.k, s_state.sigma_z, cal_flags());
    }

    resume_measure();
}

/* z_k и СКО по M отсчётам; ручной запуск задаёт B = z_k напрямую, фоновый — EMA. */
static void finish_auto_zero(void)
{
    double z = (double)s_state.az_sum / (double)DECIMATION_AZ_M;
    double var = ((double)s_state.az_sq -
                  ((double)s_state.az_sum * (double)s_state.az_sum) / (double)DECIMATION_AZ_M)
                 / (double)(DECIMATION_AZ_M - 1U);

    s_state.sigma_z = (var > 0.0) ? sqrt(var) : 0.0;

    if ((s_state.az_reset_ema != 0U) || (s_state.cal_valid == 0U)) {
        s_state.b = z;
        s_state.cal_valid = 1U;
    } else {
        s_state.b += (z - s_state.b) / DECIMATION_AZ_EMA_DIVISOR;
    }

    s_state.z_last = z;
    s_state.az_count++;
    s_state.az_active = 0U;
    s_state.az_reset_ema = 0U;

    /* зеркало Backup SRAM: быстрое сохранение {B, K, sigma_z, v_cal_uv} после Auto-Zero */
    (void)cal_store_save_bkpram(s_state.b, s_state.k, s_state.sigma_z, cal_flags());

    resume_measure();
}

/* Сброс накопления окна вне калибровки (ресинк, смена N, перегонка кольца). */
static void reset_accum(void)
{
    if ((s_state.phase == DEC_PHASE_AZ_SAMPLE) || (s_state.az_active != 0U)) {
        /* Auto-Zero продолжается заново: M отсчётов собираются с начала */
        s_state.az_sum = 0;
        s_state.az_sq = 0;
        s_state.az_filled = 0U;
        if (s_state.phase == DEC_PHASE_BREAK) {
            s_state.break_t0 = HAL_GetTick(); /* окно ожидания relays отсчитывается заново */
        }
        s_state.window_resets++;
        return;
    }
    if (s_state.ref_active != 0U) {
        /* пропажа отсчётов делает среднее REF-CHECK некорректным: калибровка
           аннулируется, K не обновляется, окно пользователя восстанавливается */
        abort_calibration("ring");
        return;
    }
    s_state.sum_n = 0;
    s_state.filled = 0U;
    s_state.window_resets++;
}

void decimation_init(void)
{
    memset(&s_state, 0, sizeof(s_state));

    /* старое содержимое кольца (до инициализации потребителя) не использовать */
    s_tail = spi_comm_ring_head();

    s_state.mode = DEC_WINDOW_MID;
    s_state.n = s_n_table[s_state.mode];
    s_state.k = DECIMATION_K_NOM;
    s_state.b = 0.0;
    s_state.cal_valid = 0U;
    s_state.ref_ok = 0U;
    s_state.az_active = 0U;
    s_state.az_reset_ema = 0U;
    s_state.ref_active = 0U;
    s_state.ref_quick = 0U;
    s_state.ref_target = DECIMATION_REF_WINDOWS;
    s_state.ref_n = DECIMATION_REF_N;
    s_state.v_cal_uv = cal_store_v_cal_uv();
    s_state.v_cal = 0.0;
    s_state.sigma_z = 0.0;
    s_state.u_out = 0.0;
    s_state.c_avg = 0.0;
    s_state.z_last = 0.0;
    s_state.k_meas = 0.0;

    /* старт: DA3 замкнут (вход подключён), DA4/DA9 разомкнуты — переход через BREAK,
       поэтому первые отсчёты не попадут в окно, пока relays не подтвердит режим */
    enter_break(RELAYS_MEASURE);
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

    /* во время REF-CHECK накопительное окно задаёт ref_n — не трогать */
    if (s_state.ref_active == 0U) {
        s_state.n = s_n_table[window];
    }
    s_state.sum_n = 0;
    s_state.filled = 0U;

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
    /* K принимается ненулевым любым по знаку: знак задаёт направление счёта
       (CONT_OUT = ~comp_s, Шаг 2.5d). Ноль и нечисловые значения — в номинал. */
    if ((k != 0.0) && isfinite(k)) {
        s_state.k = k;
    } else {
        s_state.k = DECIMATION_K_NOM;
        s_state.errors++;
    }
    s_state.sigma_z = sigma_z;
    s_state.cal_valid = (cal_valid != 0U) ? 1U : 0U;
    s_state.ref_ok = (ref_ok != 0U) ? 1U : 0U;
    s_state.v_cal_uv = cal_store_v_cal_uv();
    reset_accum();
}

void decimation_reset_calibration(void)
{
    s_state.b = 0.0;
    s_state.k = DECIMATION_K_NOM;
    s_state.sigma_z = 0.0;
    s_state.cal_valid = 0U;
    s_state.ref_ok = 0U;
    s_state.az_reset_ema = 0U;
    reset_accum();
}

uint32_t decimation_v_cal_uv(void)
{
    return cal_store_v_cal_uv();
}

double decimation_v_cal_eff(void)
{
    return (double)cal_store_v_cal_uv() * 1.0e-6 * DECIMATION_R17_DIVIDER;
}

uint8_t decimation_set_v_cal_uv(uint32_t v_cal_uv)
{
    if (cal_store_set_v_cal_uv(v_cal_uv) != 0U) {
        s_state.errors++;
        return 1U;
    }
    s_state.v_cal_uv = cal_store_v_cal_uv();
    return 0U;
}

uint8_t decimation_start_auto_zero(bool reset_ema)
{
    if (s_state.az_active != 0U || s_state.ref_active != 0U) {
        s_state.errors++;
        return 1U;
    }

    s_state.az_active = 1U;
    s_state.az_reset_ema = reset_ema ? 1U : 0U;
    /* DA3 off -> DA4 on: переход (>= 15 мс разомкнуто) и установление (>= 100 мс)
       обеспечивает relays.c, отсчёты переходного процесса отбрасываются */
    enter_break(RELAYS_ZERO);

    return 0U;
}

/* Общая часть запуска REF-CHECK: DA3 off -> DA9 on, окна N = ref_n. */
static uint8_t start_ref_check(uint8_t quick)
{
    double v_cal_eff = decimation_v_cal_eff();

    if (s_state.az_active != 0U || s_state.ref_active != 0U ||
        v_cal_eff == 0.0 || s_state.cal_valid == 0U) {
        s_state.errors++;
        return 1U;
    }

    s_state.ref_quick = quick;
    s_state.ref_target = (quick != 0U) ? DECIMATION_REF_QUICK_WINDOWS : DECIMATION_REF_WINDOWS;
    s_state.ref_n = (quick != 0U) ? DECIMATION_REF_QUICK_N : DECIMATION_REF_N;
    s_state.ref_sum = 0.0;
    s_state.ref_windows = 0U;
    s_state.ref_active = 1U;
    s_state.v_cal = v_cal_eff;
    s_state.v_cal_uv = cal_store_v_cal_uv();

    s_state.n = s_state.ref_n;
    enter_break(RELAYS_REF);

    return 0U;
}

uint8_t decimation_start_ref_check(void)
{
    return start_ref_check(0U);
}

uint8_t decimation_start_ref_check_quick(void)
{
    return start_ref_check(1U);
}

uint8_t decimation_save_calibration(void)
{
    return cal_store_save_flash(s_state.b, s_state.k, s_state.sigma_z, cal_flags());
}

void decimation_run(void)
{
    uint32_t head = spi_comm_ring_head();
    int32_t c;

    /* отставание потребителя: кольцо перезаписано, накопление обнуляется,
       B и K не трогаются; обработка отсчётов этого вызова прекращена */
    if ((uint32_t)(head - s_tail) >= SPI_COMM_RING_SIZE) {
        s_tail = head;
        s_state.ring_overruns++;
        s_state.errors++;
        reset_accum();
        return;
    }

    if (s_state.phase == DEC_PHASE_BREAK) {
        /* переход реле: отсчёты установления не накапливаются нигде */
        while (s_tail != head) {
            s_tail++;
            s_state.settled_discarded++;
        }
        if (relays_ready() && (relays_active() == s_state.break_target)) {
            if (s_state.az_active != 0U) {
                s_state.phase = DEC_PHASE_AZ_SAMPLE;
                s_state.az_sum = 0;
                s_state.az_sq = 0;
                s_state.az_filled = 0U;
            } else if (s_state.ref_active != 0U) {
                s_state.phase = DEC_PHASE_REF_SAMPLE;
                s_state.sum_n = 0;
                s_state.filled = 0U;
            } else {
                s_state.phase = DEC_PHASE_WINDOW;
                s_state.sum_n = 0;
                s_state.filled = 0U;
            }
            s_state.window_resets++;
        } else if ((HAL_GetTick() - s_state.break_t0) > DECIMATION_BREAK_TIMEOUT_MS) {
            abort_calibration("relay");
        }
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
                break; /* дальнейшие отсчёты относятся к переходу в измерение */
            }
        } else if (s_state.phase == DEC_PHASE_REF_SAMPLE) {
            s_state.sum_n += (int64_t)c;
            s_state.filled++;
            if (s_state.filled >= s_state.n) {
                finish_window();
                if (s_state.phase != DEC_PHASE_REF_SAMPLE) {
                    break; /* REF-CHECK завершён -> BREAK возврата в измерение */
                }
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
    out->v_cal_uv = cal_store_v_cal_uv();
    out->k_meas = s_state.k_meas;
    out->cal_valid = s_state.cal_valid;
    out->ref_ok = s_state.ref_ok;
    out->az_active = s_state.az_active;
    out->az_reset_ema = s_state.az_reset_ema;
    out->ref_active = s_state.ref_active;
    out->ref_quick = s_state.ref_quick;
    out->relay_mode = (uint8_t)relays_requested();
    out->phase = s_state.phase;
    out->az_count = s_state.az_count;
    out->ref_count = s_state.ref_count;
    out->ref_windows = s_state.ref_windows;
    out->ring_overruns = s_state.ring_overruns;
    out->window_resets = s_state.window_resets;
    out->settled_discarded = s_state.settled_discarded;
    out->break_aborts = s_state.break_aborts;
    out->errors = s_state.errors;
}
