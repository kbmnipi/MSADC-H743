# CONTEXT — план работ проекта MSADC-H743

## 1. Текущий статус

- **Аналоговая плата:** физически доработана и готова (канон — `docs/08_ANALOG_BOARD_MAP.md`).
- **Документация:** сведена к единому канону (`AGENTS.md`, `HARDWARE_CONNECTIONS.md`, `01`–`04`, `08`).
- **Этап 1 (ПЛИС) — ЗАВЕРШЁН (Шаги 1.1–1.3):** RTL с `CONT_OUT` и `pll_lock_in = lock_sync_q[1]`; проект Quartus `fpga/msadc_fpga` (`.qpf/.qsf/.sdc`), пины зафиксированы (`CLK_50M = PIN_25`, сигналы AFE/SPI — гребёнка `P4`); `pll_system` (ALTPLL 50→100 МГц) подключён, тайминг на `100 МГц` закрыт (`+1.359 нс`, `Fmax 115.73 МГц`); ресурсы `341 LE / 175 FF / 1 PLL`.
- **Прошивка/отладчик:** `USB Blaster [USB-0]` проверен на `EP4CE6E22` (JTAG ID `020F10DD`): загрузка `.sof` в SRAM и программирование `EPCS4` (`msadc_fpga.jic` через SFL-загрузчик) — успешно; цепочка JTAG стабильна.
- **MCU (`src/`):** среда — PlatformIO (`weact_mini_h743vitx`, `stm32cube`); Шаг 2.1 завершён (линкер `ld/stm32h743vit6_msadc.ld`, сборка/map/stack); Шаг 2.2 завершён (`SystemClock_Config()` `480 МГц`, `PE7` (`AD7`)/`PE3`/`PC13`, `USART3` `115200 8N1`, `.dtcm` loadable copy); Шаг 2.3 завершён (`spi_comm`: побайтовый конвейер `SPI1`/`EXTI1` с priming-кадром, ISR-владелец шины); Шаг 2.4 завершён (`decimation` `N=32/80/256/320`, `Auto-Zero M=80`, `REF-CHECK`, `cal_store`: журнал `Bank2 Sector7` + зеркало Backup SRAM); Шаг 2.5a завершён (`st7735` `SPI4` `PE10..PE14` `INITR_GREENTAB`/`RGB`, буфер кадра `40 960 Б` в `.axi_sram`, `IWDG1` `LSI/64` reload `800` (`1.09…3.01 с`), UI статус/`U_out`/параметры).
- **Реле аналоговой платы (переназначено 03.12.2026, гребёнка `PE7/PE8/PE9` на плате MCU запаяна):** `DA4 = AD7 (PE7)` — авто-нуль `1—1′` на «мекку»; `DA9 = AD8 (PE8)` — инжекция `U_ион` через `R17 = 2 кОм ±0.5 %` на `1—1′` (`V_cal_eff = U_ион * 75.0 / 77.0 = 6.818 В`, константа `DECIMATION_V_CAL_EFF`); `DA3 = AD6 (PE9)` — входной ключ `U_in → 1—1′`. Матрица состояний реле по режимам — `08_ANALOG_BOARD_MAP.md` §1.

> **СЛЕДУЮЩИЙ АКТИВНЫЙ ШАГ: Шаг 2.5b — клавиатура `4×4` (`PC0..PC3` / `PB0, PB1, PC4, PC5`) и стендовая отладка с аналоговой платой**

---

## 2. Пошаговый план работ

> **Правило выполнения:** двигаться по одному шагу за раз с проверкой результата (симуляция / синтез / сборка). Задачи субагенту ставить **строго по одной и последовательно**.

### Этап 1 — Завершение ПЛИС и проекта Quartus (ВЫПОЛНЕН)

- **Шаг 1.1 — Правки RTL (`top.sv`, `fors_generator.sv`) — ВЫПОЛНЕНО:**
  1. Добавить выходной порт `CONT_OUT` в `top.sv` (`assign CONT_OUT = comp_s;`).
  2. Подключить `.pll_lock_in (lock_sync_q[1])` в `u_spi` (`top.sv`).
  3. Поправить устаревшие комментарии `-> ADG419 CONT+` у `FORS_OUT` на `-> DA17 FORS`.
  4. Проверить компиляцию в ModelSim (`vlog -sv -svinputport=var`) и синтез в Quartus (`quartus_map` / `quartus_fit`).

- **Шаг 1.2 — Проект Quartus и пины (`.qpf`, `.qsf`, `.sdc`) — ВЫПОЛНЕНО:**
  1. Назначить физические пины платы `EP4CE6E22C8N` (`CLK_50M = PIN_24/25`, `RST_N = PIN_88`, остальные IO — на свободных гребёнках `P2/P3/P4`) и обновить `docs/HARDWARE_CONNECTIONS.md` и `docs/03_FPGA_ARCHITECTURE.md`.
  2. Создать проект Quartus (`.qpf`, `.qsf`, top-level `top`) и `.sdc` (`derive_clocks`, `set_false_path` на асинхронные входы и цепочки сброса).

- **Шаг 1.3 — Генерация `pll_system` (`50 → 100 МГц`) — ВЫПОЛНЕНО** (MegaWizard ALTPLL, подключение в `top.sv`, SDC `derive_pll_clocks`, тайминг на `100 МГц` закрыт; прошивка `EPCS4` через JTAG — успешна):
  1. Сгенерировать `pll_system` через Quartus MegaWizard (вход `50 МГц`, выход `100 МГц`, сигнал `locked`).
  2. Удалить две строки-заглушки в `top.sv` и подключить `pll_system`.
  3. Проверить `quartus_sta` (тайминг при `10 нс`) и `Signal Tap`: `FORS = 800 Гц` (`125 000` тактов), `RDY = 5.12 мкс` (`512` тактов), `CONT_OUT` и `DIAG/EDGES`.

### Этап 2 — Прошивка STM32H743 (PlatformIO)

- **Шаг 2.1 — Линкер и каркас сборки — ВЫПОЛНЕНО:**
  1. Собственный `.ld`-скрипт `ld/stm32h743vit6_msadc.ld` по `RM0433 Rev 9` (`Table 7`, `Table 15`): `FLASH = 1920K`, сектор калибровки `CAL_FLASH = 0x081E0000..0x081FFFFF` (`Bank2 Sector7`) не линкуется; стек (`_estack = 0x20020000`) и `.dtcm`/`.dtcm_bss` в `DTCM 128K`; `.data`/`.bss`/`.axi_sram` в `AXI SRAM 512K`; `.itcm` в `ITCM 64K`; `.backup_sram` в `Backup SRAM 0x38800000 4K`; резервные области `SRAM1 128K @0x30000000`, `SRAM2 128K @0x30020000`, `SRAM3 32K @0x30040000`, `SRAM4 64K @0x38000000`.
  2. `platformio.ini`: `board_build.ldscript`, `-fstack-usage`, `-Wl,-Map=${BUILD_DIR}/firmware.map`.
  3. `src/main.c`: явная очистка `.dtcm*` + `HAL_Init()` + `while (1)`; сборки `release` и `debug` — успешны (`firmware.bin` `3256` / `3412 Б`), `firmware.map`: `.isr_vector = 0x08000000`, `.data = 0x24000000`, `.bss = 0x24000010`, `.dtcm* = 0x20000000`, `._user_heap_stack = 0x20000000..0x20004200` (куча `512 Б` + стек `16 КБ`), `.backup_sram = 0x38800000`.

- **Шаг 2.2 — Тактирование, GPIO и отладочный UART — ВЫПОЛНЕНО:**
  1. `SystemClock_Config()`: `HSE 25 МГц -> PLL1 480 МГц` (`PLLM=5`, `PLLN=96`, `PLLP=1`, `PLLQ=4`, `PLLR=2`), `LSE 32.768 кГц`, `AHB/APB = DIV2` (`HCLK/PCLK ≈ 240/120 МГц`), `FLASH_LATENCY_4`, `VOS0`, `PLL1Q -> SPI1/2/3`.
  2. GPIO: `PE7` (`AD7`) заранее `HIGH` до Output, `PE3` LED off, `PC13` кнопка pull-down; `USART3` `PD8/PD9`, `115200 8N1`.
  3. `.dtcm` в линкере сделана loadable из Flash (`_sidtcm`), `main.c` копирует `.dtcm` и обнуляет `.dtcm_bss`; сборки `release`/`debug` — успешны (`firmware.bin` `17340` / `17972 Б`).
  4. Платная проверка: добавлены `SysTick_Handler()` (`HAL_IncTick()`) и `HAL_InitTick()` после clock config; полный баннер USART3 получен через COM3: `MSADC-H743 SYS=480000000 HCLK=240000000 PCLK1=120000000`.

- **Шаг 2.3 — Драйвер связи с ПЛИС (`spi_comm` + `EXTI1` / `SPI1` ISR) — ВЫПОЛНЕНО:**
  1. Настроить `PA1` (`EXTI1`) и `SPI1` (`PA4` soft CS, `PA5..PA7`, Mode 0, `3.75 МГц` на заглушке / `7.5 МГц` после PLL).
  2. Реализовать 1-байтовый конвейерный обмен с переключением `CSN` на каждый байт, арбитражем в ISR и безопасным 24-битным знаковым расширением.
  3. Сверить приём с `STATUS`, `DIAG/EDGES` и `Signal Tap` (платная сверка — на стенде, Шаг 2.5b).

- **Шаг 2.4 — Децимация, `Auto-Zero` и хранение калибровки — ВЫПОЛНЕНО:**
  1. Реализовать `decimation` (`N = 32 / 80 / 256 / 320`, `int64` сумма, `FORS_RATE = 800`), `Auto-Zero` (`M = 80`, управление `AD7 = PE7`), `REF-CHECK` и сохранение `{B, K, σ_z, CRC-32}` в `Backup SRAM` + Flash `0x081E0000`.

- **Шаг 2.5 — UI (`ST7735` + `4×4`) и стендовая отладка:**
  1. **Шаг 2.5a — ВЫПОЛНЕНО (проверено на плате 03.12.2026):** `src/st7735.c/h` — `SPI4` master SIMPLEX_TX (`SCK=PE12`/`MOSI=PE14` AF5, `D2PCLK2 120 МГц / 16 = 7.5 МГц`, Mode 0), софт-CS `PE11` + `SSM/SSI` (аппаратный NSS не участвует, иначе мастер выставляет `MODF`), `DC=PE13`, `BL=PE10` активный `LOW`; инициализация `INITR_GREENTAB` (канон Adafruit ST7735R, окна `CASET 2..129` / `RASET 1..160`, `INVOFF`), палитра `RGB` (`MADCTL=0xC0` без BGR); выдержка `>= 150 мс` после `SYS_RESET`; буфер кадра `128x160 RGB565 = 40 960 Б` в `.axi_sram @ 0x24000260`; неблокирующий `st7735_flush_step()` (до 2 строк/проход); шрифт `5x7` с масштабами `x1..x4`; `IWDG1` (`LSI/64`, reload `800` — `1.09…3.01 с`, nominal `1.60 с`) кормится из `main loop`, подкормка в задержках инициализации дисплея и вокруг `HAL_FLASHEx_Erase` в `cal_store.c`; UI: статус (`N`, режим, `CAL`, `FLT`), крупно `U_out` (автовыбор `мВ`/`В`), `B`, `K`, `sigma_z`, `DIAG/STATUS`, счётчики ошибок. Платные находки: `COMM=0b01` — это SIMPLEX_TX (у LL `LL_SPI_SIMPLEX_TX=SPI_CFG2_COMM_0`, `0b10` — SIMPLEX_RX); первая запись `CFG2` сразу после тактирования `SPI4` теряется (бит `MASTER`) — драйвер делает контрольное чтение и повторную запись (счётчик `st7735_cfg_retries()`, на плате = 1). Стенд: `acc` растёт `800/с`, `ST=02` (PLL lock), `DG=01`, окон `N=80` 10/с, `late/rej/err=0`, циклов IWDG нет — `spi_comm` подтверждён на плате впервые.
  2. **Шаг 2.5b — следующий:** клавиатура `4×4` (`PC0..PC3` / `PB0, PB1, PC4, PC5`); визуальная сверка профиля дисплея на реальном модуле (ориентация/смещения/цвета, крупный вывод `U_out`); стендовые замеры с подключённой аналоговой платой: распайка `DA3/DA4/DA9` (`PE9/PE7/PE8`) и `R17 = 2 кОм` (прозвонка), `Auto-Zero` с разомкнутым `DA3`, `REF-CHECK` через `DA9` с `V_cal_eff = 6.818 В` (вызов `decimation_start_ref_check(DECIMATION_V_CAL_EFF)`), фактическое `K` (`DIAG/EDGES`), шум `σ_z`. (Приём `STATUS`/`DIAG` по `SPI1` уже подтверждён на плате на Шаге 2.5a.)

---

## 3. Ключевые инварианты

- `tick_start` — единая опора ПЛИС; `clk_100m`, `sys_rst_n`, `tick_start` не ретаймить; `shadow_rdy.shadow_in` подключён к `updown_counter.live`.
- `SPI1`: только 1-байтовые транзакции с priming-кадром, владелец шины — ISR.
- `SATURATION_FAULT` — sticky-флаг (`|C| > 120 000` за 8 периодов, сбрасывается только перезапуском ПЛИС).
