/*
 * decimation.h — Шаг 2.4a: децимация (окно N периодов), Auto-Zero (M = 80), REF-CHECK.
 *
 * Канон: docs/01_SYSTEM_STRATEGY.md 6-7, docs/02_MATHEMATICAL_MODEL.md 1.4 и 2,
 * docs/04_MCU_ARCHITECTURE.md 4-5.
 *
 * Поток отсчётов потребляется из кольца spi_comm (DTCM) потребителем: модуль хранит
 * собственный индекс tail и читает spi_comm_ring_at(tail) до spi_comm_ring_head().
 * Все вызовы — только из главного цикла: модуль не содержит ISR и не обращается к SPI1.
 * Окно N задаётся в периодах, длительность W = N / DECIMATION_FORS_RATE_HZ.
 */
#ifndef DECIMATION_H
#define DECIMATION_H

#include <stdint.h>

/* Поток отсчётов: 800 Гц @ ядро ПЛИС 100 МГц (400 Гц на заглушке 50 МГц). */
#define DECIMATION_FORS_RATE_HZ 800U

/* K_v,nom = Uop * Rc / (Rop * T_ticks) = 7 * 75 / (20 * 125000) = 210 мкВ/код */
#define DECIMATION_K_NOM 210.0e-6

/* Auto-Zero: M = 80 отсчётов (кратно 80 -> точное подавление 50 и 60 Гц),
   выдержка установления >= 100 мс, EMA: B += (z_k - B) / 20 */
#define DECIMATION_AZ_M 80U
#define DECIMATION_AZ_SETTLE_MS 100U
#define DECIMATION_AZ_EMA_DIVISOR 20.0

/* REF-CHECK: >= 4 окна N = 320 при заданном V_cal, допуск K = +/-2 % от DECIMATION_K_NOM */
#define DECIMATION_REF_WINDOWS 4U
#define DECIMATION_REF_N 320U
#define DECIMATION_REF_TOLERANCE 0.02

/* Номинал V_cal_eff для REF-CHECK: инжекция U_ион = 7.0 В через R17 = 2 кОм (DA9),
   Rc = R39 = 75 кОм: V_cal_eff = U_ион * Rc / (Rc + R17) = 7 * 75 / 77 = 6.818 В */
#define DECIMATION_V_CAL_EFF (7.0 * 75.0 / 77.0)

/* Линейный код окна (младший разряд таблицы docs/02 2.2) */
typedef enum {
    DEC_WINDOW_FAST = 0,     /* N = 32,  W = 40 ms  @ 800 Гц */
    DEC_WINDOW_MID = 1,      /* N = 80,  W = 100 ms @ 800 Гц */
    DEC_WINDOW_HIGH50 = 2,   /* N = 256, W = 320 ms @ 800 Гц */
    DEC_WINDOW_HIGHBOTH = 3, /* N = 320, W = 400 ms @ 800 Гц */
    DEC_WINDOW_COUNT = 4
} decimation_window_t;

typedef enum {
    DEC_PHASE_WINDOW = 0,    /* непрерывное накопление окна N */
    DEC_PHASE_AZ_SETTLE = 1, /* AD7 = LOW, вход замкнут, отсчёты установления отбрасываются */
    DEC_PHASE_AZ_SAMPLE = 2  /* сбор M = 80 отсчётов нуля */
} decimation_phase_t;

typedef struct {
    uint16_t n;               /* текущее окно N в периодах */
    uint16_t filled;          /* отсчётов накоплено в текущем окне */
    uint32_t windows_done;    /* монотонный счётчик завершённых окон */
    int64_t sum_n;            /* точная сумма C[k] текущего окна */
    double c_avg;             /* C_avg_N последнего завершённого окна, коды */
    double u_out;             /* U_out = (C_avg_N - B) * K, В */
    double b;                 /* базовая линия B, коды */
    double k;                 /* масштаб K, В/код */
    double sigma_z;           /* СКО Auto-Zero, коды */
    double z_last;            /* z_k последнего завершённого Auto-Zero, коды */
    double v_cal;             /* образцовое напряжение запущенного/завершённого REF-CHECK, В */
    double k_meas;            /* K, измеренный последним REF-CHECK, В/код */
    uint8_t cal_valid;        /* 1 = B задана первым Auto-Zero */
    uint8_t ref_ok;           /* 1 = k_meas в допуске DECIMATION_REF_TOLERANCE */
    uint8_t az_active;        /* 1 = Auto-Zero выполняется (AD7 = LOW) */
    uint8_t ref_active;       /* 1 = REF-CHECK выполняется */
    decimation_phase_t phase;
    uint32_t az_count;        /* монотонный счётчик завершённых Auto-Zero */
    uint32_t ref_count;       /* монотонный счётчик завершённых REF-CHECK */
    uint16_t ref_windows;     /* завершённые окна текущего REF-CHECK, 0..4 */
    uint32_t ring_overruns;   /* потерянные отсчёты кольца (отставание потребителя) */
    uint32_t window_resets;   /* сбросы накопления окна (ресинк / смена N / Auto-Zero) */
    uint32_t az_discarded;    /* отсчёты установления, отброшенные Auto-Zero */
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

/* Шаг 2.4b: применение восстановленной из cal_store калибровки. Накопление окна
   сбрасывается; k <= 0 отбрасывается (остаётся DECIMATION_K_NOM) и учитывается в errors. */
void decimation_apply_calibration(double b, double k, double sigma_z,
                                  uint8_t cal_valid, uint8_t ref_ok);

/* Шаг 2.4b: сброс калибровки в номинал (B = 0, K = DECIMATION_K_NOM, sigma_z = 0) */
void decimation_reset_calibration(void);

/* 0 = запущено, 1 = занято (уже выполняется калибровка) */
uint8_t decimation_start_auto_zero(void);

/* 0 = запущено, 1 = занято, v_cal == 0 или базовая линия ещё не задана (нужен Auto-Zero).
   Временно устанавливает окно N = 320, после завершения восстанавливает прежнее окно. */
uint8_t decimation_start_ref_check(double v_cal);

/* Неблокирующий шаг: потребление кольца, FSM Auto-Zero / REF-CHECK. Главный цикл,
   вызывать часто (на каждом проходе). */
void decimation_run(void);

void decimation_get_status(decimation_status_t *out);

#endif /* DECIMATION_H */
