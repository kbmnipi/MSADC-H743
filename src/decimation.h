/*
 * decimation.h — Шаг 2.4 / 2.5b: децимация (окно N периодов), Auto-Zero (M = 80),
 * REF-CHECK (фоновый N = 80 и ручной N = 320 x 4), управление тремя реле.
 *
 * Канон: docs/01_SYSTEM_STRATEGY.md 6-7, docs/02_MATHEMATICAL_MODEL.md 1.4 и 2,
 * docs/04_MCU_ARCHITECTURE.md 4-5, docs/08_ANALOG_BOARD_MAP.md 1 (матрица реле).
 *
 * Поток отсчётов потребляется из кольца spi_comm (DTCM) потребителем: модуль хранит
 * собственный индекс tail и читает spi_comm_ring_at(tail) до spi_comm_ring_head().
 * Все вызовы — только из главного цикла: модуль не содержит ISR и не обращается к SPI1.
 * Окно N задаётся в периодах, длительность W = N / DECIMATION_FORS_RATE_HZ.
 *
 * РЕЛЕ (Шаг 2.5b). FSM запрашивает целевой режим модуля relays и ждёт relays_ready():
 * break-before-make (>= 15 мс все разомкнуто) и установление (>= 100 мс) обеспечивает
 * relays.c, поэтому одновременно LOW может быть только одно из DA3 / DA4 / DA9.
 * Последовательности:
 *   Auto-Zero   : DA3 off -> DA4 on -> M = 80 -> DA4 off -> DA3 on
 *   REF-CHECK   : DA3 off -> DA9 on -> окна N -> DA9 off -> DA3 on
 * Отсчёты break/settle/возврата в измерение отбрасываются (settled_discarded).
 *
 * V_cal (Шаг 2.5b): образцовое напряжение берётся из cal_store (v_cal_uv, мкВ,
 * U_ион на входе DA9) и пересчитывается с учётом делителя R17 = 1.0000 кОм
 * (Vishay Z201T) / Rc = R39 = 75 кОм: V_cal_eff = (v_cal_uv * 1e-6) * (75.0 / 76.0).
 */
#ifndef DECIMATION_H
#define DECIMATION_H

#include <stdbool.h>
#include <stdint.h>

/* Поток отсчётов: 800 Гц @ ядро ПЛИС 100 МГц (400 Гц на заглушке 50 МГц). */
#define DECIMATION_FORS_RATE_HZ 800U

/* K_v,nom = Uop * Rc / (Rop * T_ticks) = 7 * 75 / (20 * 125000) = 210 мкВ/код.
   Номинал положительный; измеренный K может быть отрицательным (знак закреплён
   инверсией CONT_OUT = ~comp_s, docs/03 2.1) — допуск проверяется по |K|. */
#define DECIMATION_K_NOM 210.0e-6

/* Делитель инжекции REF-CHECK: R17 = 1.0000 кОм (Vishay Z201T, DA9)
   последовательно с Rc = R39 = 75 кОм */
#define DECIMATION_R17_DIVIDER (75.0 / 76.0)

/* Номинал V_cal_eff: U_ион = 7.093 В (CAL_V_CAL_UV_DEFAULT)
   -> 7.093 * 75 / 76 = 6.999671... В */
#define DECIMATION_V_CAL_EFF (7.093 * DECIMATION_R17_DIVIDER)

/* Auto-Zero: M = 80 отсчётов (кратно 80 -> точное подавление 50 и 60 Гц).
   Ручной запуск (reset_ema = true) задаёт B = z_k напрямую. Фоновый запуск
   autocal (reset_ema = false) использует EMA B += (z_k - B) / 20, кроме самого
   первого запуска (cal_valid = 0), где B также задаётся z_k. Установление после
   замыкания DA4 обеспечивает relays.c (RELAYS_SETTLE_MS >= DECIMATION_AZ_SETTLE_MS). */
#define DECIMATION_AZ_M 80U
#define DECIMATION_AZ_SETTLE_MS 100U
#define DECIMATION_AZ_EMA_DIVISOR 20.0

/* Ручной REF-CHECK: 4 окна N = 320 при заданном V_cal, допуск |K| = +/-2 % от номинала,
   принятый K (со знаком измерения) записывается в журнал Flash. */
#define DECIMATION_REF_WINDOWS 4U
#define DECIMATION_REF_N 320U
#define DECIMATION_REF_TOLERANCE 0.02

/* Фоновый REF-CHECK: 1 окно N = 80 (100 мс @ 800 Гц), K обновляется только в
   DTCM и зеркале Backup SRAM, без записей во Flash. */
#define DECIMATION_REF_QUICK_WINDOWS 1U
#define DECIMATION_REF_QUICK_N 80U

/* Прерывание калибровки, если relays не переходят в целевой режим за это время */
#define DECIMATION_BREAK_TIMEOUT_MS 1000U

/* Линейный код окна (младший разряд таблицы docs/02 2.2) */
typedef enum {
    DEC_WINDOW_FAST = 0,     /* N = 32,  W = 40 ms  @ 800 Гц */
    DEC_WINDOW_MID = 1,      /* N = 80,  W = 100 ms @ 800 Гц */
    DEC_WINDOW_HIGH50 = 2,   /* N = 256, W = 320 ms @ 800 Гц */
    DEC_WINDOW_HIGHBOTH = 3, /* N = 320, W = 400 ms @ 800 Гц */
    DEC_WINDOW_COUNT = 4
} decimation_window_t;

typedef enum {
    DEC_PHASE_WINDOW = 0,    /* непрерывное накопление окна N (DA3 = LOW) */
    DEC_PHASE_BREAK = 1,     /* переход реле в break_target; отсчёты отбрасываются */
    DEC_PHASE_AZ_SAMPLE = 2, /* сбор M = 80 отсчётов нуля (DA4 = LOW) */
    DEC_PHASE_REF_SAMPLE = 3 /* accumulation окон REF-CHECK (DA9 = LOW) */
} decimation_phase_t;

typedef struct {
    uint16_t n;               /* текущее окно N в периодах */
    uint16_t filled;          /* отсчётов накоплено в текущем окне */
    uint32_t windows_done;    /* монотонный счётчик завершённых окон */
    int64_t sum_n;            /* точная сумма C[k] текущего окна */
    double c_avg;             /* C_avg_N последнего завершённого окна, коды */
    double u_out;             /* U_out = (C_avg_N - B) * K, В (замораживается при AZ/REF) */
    double b;                 /* базовая линия B, коды */
    double k;                 /* масштаб K, В/код; знак может быть отрицательным */
    double sigma_z;           /* СКО Auto-Zero, коды */
    double z_last;            /* z_k последнего завершённого Auto-Zero, коды */
    double v_cal;             /* V_cal_eff запущенного/завершённого REF-CHECK, В */
    uint32_t v_cal_uv;        /* образцовое напряжение (U_ион до делителя), мкВ */
    double k_meas;            /* K последнего REF-CHECK, В/код (со знаком измерения) */
    uint8_t cal_valid;        /* 1 = B задана первым Auto-Zero */
    uint8_t ref_ok;           /* 1 = |k_meas| в допуске DECIMATION_REF_TOLERANCE */
    uint8_t az_active;        /* 1 = Auto-Zero выполняется */
    uint8_t az_reset_ema;     /* 1 = активный запуск Auto-Zero: ручной, B = z_k напрямую */
    uint8_t ref_active;       /* 1 = REF-CHECK выполняется */
    uint8_t ref_quick;        /* род REF-CHECK: 1 = фоновый (N = 80, без Flash), 0 = ручной;
                                 после завершения сохраняется как род последнего завершённого */
    uint8_t relay_mode;       /* relays_mode_t, запрашиваемый FSM (0 = нет запроса) */
    decimation_phase_t phase;
    uint32_t az_count;        /* монотонный счётчик завершённых Auto-Zero */
    uint32_t ref_count;       /* монотонный счётчик завершённых REF-CHECK */
    uint16_t ref_windows;     /* завершённые окна текущего REF-CHECK */
    uint32_t ring_overruns;   /* потерянные отсчёты кольца (отставание потребителя) */
    uint32_t window_resets;   /* сбросы накопления окна (ресинк / смена N / калибровка) */
    uint32_t settled_discarded; /* отсчёты, отброшенные в break/settle/возврате в измерение */
    uint32_t break_aborts;    /* калибровки, прерванные по DECIMATION_BREAK_TIMEOUT_MS */
    uint32_t errors;          /* неверные аргументы и запрещённые переходы FSM */
} decimation_status_t;

void decimation_init(void);

/* 0 = OK, 1 = неверный режим. Смена N сбрасывает накопление окна (B не трогается). */
uint8_t decimation_set_window(decimation_window_t window);
decimation_window_t decimation_get_window(void);
uint16_t decimation_window_periods(void);   /* текущий N */
uint32_t decimation_window_ms(void);        /* W = N * 1000 / DECIMATION_FORS_RATE_HZ */

/* Сброс накопления окна без изменения B (запрос сторожевого таймера потока данных) */
void decimation_reset_window(void);

/* Применение восстановленной из cal_store калибровки. Накопление окна
   сбрасывается; k = 0 и нечисловые k отбрасываются (остаётся DECIMATION_K_NOM)
   и учитываются в errors; ненулевой k принимается любым по знаку.
   Образцовое напряжение (v_cal_uv) восстанавливает сам cal_store. */
void decimation_apply_calibration(double b, double k, double sigma_z,
                                  uint8_t cal_valid, uint8_t ref_ok);

/* Сброс калибровки в номинал (B = 0, K = DECIMATION_K_NOM, sigma_z = 0) */
void decimation_reset_calibration(void);

/* Действующее образцовое напряжение: v_cal_uv (мкВ) и V_cal_eff после делителя R17/Rc */
uint32_t decimation_v_cal_uv(void);
double decimation_v_cal_eff(void);
/* 0 = принято, 1 = отклонено (0 или > CAL_V_CAL_UV_MAX). Значение передаётся в cal_store. */
uint8_t decimation_set_v_cal_uv(uint32_t v_cal_uv);

/* 0 = запущено, 1 = занято (уже выполняется калибровка).
   reset_ema = true: ручной Auto-Zero (меню 3 / PC13), B = z_k напрямую.
   reset_ema = false: фоновый Auto-Zero из autocal, B обновляется EMA. */
uint8_t decimation_start_auto_zero(bool reset_ema);

/* Ручной REF-CHECK: 4 окна N = 320, принятый K -> журнал Flash + зеркало Backup SRAM.
   0 = запущено, 1 = занято или базовая линия ещё не задана (нужен Auto-Zero). */
uint8_t decimation_start_ref_check(void);

/* Фоновый REF-CHECK: 1 окно N = 80 (100 мс), K -> только DTCM + зеркало Backup SRAM. */
uint8_t decimation_start_ref_check_quick(void);

/* Сохранить текущее состояние калибровки {B, K, sigma_z, v_cal_uv} в журнал Flash
   и зеркало Backup SRAM (пункт меню SET VREF). 0 = сохранено, 1 = ошибка записи. */
uint8_t decimation_save_calibration(void);

/* Неблокирующий шаг: потребление кольца, FSM реле / Auto-Zero / REF-CHECK. Главный цикл,
   вызывать часто (на каждом проходе). */
void decimation_run(void);

void decimation_get_status(decimation_status_t *out);

#endif /* DECIMATION_H */
