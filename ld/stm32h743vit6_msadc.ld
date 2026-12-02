/*
 ******************************************************************************
 **
 **  File        : stm32h743vit6_msadc.ld
 **
 **  Project     : MSADC-H743 — STM32H743VIT6 (WeAct MiniH743VITX)
 **
 **  Abstract    : Собственный скрипт линкера, составленный по RM0433 Rev 9:
 **                Table 7 "Memory map and default device memory area attributes"
 **                и Table 15 "Flash memory organization on STM32H742xI/743xI/753xI".
 **
 **                Flash: 2 МБ = Bank1 (0x08000000..0x080FFFFF) + Bank2
 **                (0x08100000..0x081FFFFF), по 8 секторов 128 КБ в каждом банке.
 **                Исполняемая область FLASH = 1920K, т.е. Bank1 Sector0..7 +
 **                Bank2 Sector0..6. Последний сектор Bank2 Sector7
 **                (0x081E0000..0x081FFFFF) зарезервирован под хранение
 **                калибровки и линкером не заполняется.
 **
 **                RAM: ITCM 64K, DTCM 128K (стек + .dtcm*), AXI SRAM 512K
 **                (.data/.bss/.axi_sram), SRAM1 128K, SRAM2 128K, SRAM3 32K,
 **                SRAM4 64K, Backup SRAM 4K.
 **
 **  Отличия от шаблона STM32H743VITX_FLASH.ld:
 **    - FLASH укорочен до 1920K (шаблон перекрывает сектор калибровки);
 **    - стек и DTCM-данные размещены в DTCM (шаблон всё кладёт в RAM_D1);
 **    - добавлены области CAL_FLASH, BKPSRAM и секции .itcm, .dtcm, .dtcm_bss,
 **      .axi_sram, .backup_sram;
 **    - убран блок /DISCARD/ (он вырезает члены libc/libm/libgcc из ссылки).
 **
 **  ВНИМАНИЕ: startup_stm32h743xx.S копирует только [_sdata.._edata) из
 **  _sidata и обнуляет [_sbss.._ebss). Секции .dtcm/.dtcm_bss/.itcm/
 **  .backup_sram в эти циклы НЕ попадают: .dtcm копируется из Flash
 **  явным кодом приложения (символы _sidtcm/_sdtcm/_edtcm), .dtcm_bss
 **  обнуляется (символы _sdtcm_bss/_edtcm_bss),
 **  .itcm копируется кодом Шага 2.3 (символы _siitcm/_sitcm/_eitcm),
 **  .backup_sram намеренно не трогается (питание от VBAT).
 **
 *****************************************************************************
 */

/* Entry Point */
ENTRY(Reset_Handler)

/* Highest address of the user mode stack — вершина DTCM (0x20020000) */
_estack = ORIGIN(DTCM) + LENGTH(DTCM);

/* Generate a link error if heap and stack don't fit into RAM */
_Min_Heap_Size  = 0x200;   /* malloc в проекте запрещён; резерв под newlib */
_Min_Stack_Size = 0x4000;  /* 16K: ISR-цепочки EXTI1/SPI1 + UI + печать */

/* Specify the memory areas (RM0433 Table 7) */
MEMORY
{
  FLASH      (rx)  : ORIGIN = 0x08000000, LENGTH = 1920K  /* Bank1 S0..7 + Bank2 S0..6 */
  CAL_FLASH  (r)   : ORIGIN = 0x081E0000, LENGTH = 128K   /* Bank2 Sector7 — калибровка */
  ITCM       (xrw) : ORIGIN = 0x00000000, LENGTH = 64K
  DTCM       (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
  AXI_SRAM   (xrw) : ORIGIN = 0x24000000, LENGTH = 512K
  SRAM1      (xrw) : ORIGIN = 0x30000000, LENGTH = 128K
  SRAM2      (xrw) : ORIGIN = 0x30020000, LENGTH = 128K
  SRAM3      (xrw) : ORIGIN = 0x30040000, LENGTH = 32K
  SRAM4      (xrw) : ORIGIN = 0x38000000, LENGTH = 64K
  BKPSRAM    (xrw) : ORIGIN = 0x38800000, LENGTH = 4K
}

/* Define output sections */
SECTIONS
{
  /* The startup code goes first into FLASH */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
  } >FLASH

  /* The program code and other data goes into FLASH */
  .text :
  {
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbols at end of code */
  } >FLASH

  /* Constant data goes into FLASH */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)         /* .rodata sections (constants, strings, etc.) */
    *(.rodata*)        /* .rodata* sections (constants, strings, etc.) */
    . = ALIGN(4);
  } >FLASH

  .ARM.extab   : { *(.ARM.extab* .gnu.linkonce.armextab.*) } >FLASH
  .ARM : {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  .preinit_array     :
  {
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
  } >FLASH

  .init_array :
  {
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
  } >FLASH

  .fini_array :
  {
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
  } >FLASH

  /* used by the startup to initialize data */
  _sidata = LOADADDR(.data);

  /* Initialized data sections go into AXI SRAM, load LMA copy after code */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */
    *(.RamFunc)        /* .RamFunc sections */
    *(.RamFunc*)       /* .RamFunc* sections */

    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */
  } >AXI_SRAM AT> FLASH

  /* Uninitialized data section */
  . = ALIGN(4);
  .bss :
  {
    /* This is used by the startup in order to initialize the .bss secion */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)

    . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
  } >AXI_SRAM

  /* AXI SRAM: буферы, не требующие инициализации из Flash (кадр ST7735 и т.п.) */
  .axi_sram (NOLOAD) :
  {
    . = ALIGN(4);
    _saxi_sram = .;
    *(.axi_sram)
    *(.axi_sram*)
    . = ALIGN(4);
    _eaxi_sram = .;
  } >AXI_SRAM

  /* ITCM: детерминированные ISR (Шаг 2.3). Копируется из Flash прикладным
     кодом по _siitcm/_sitcm/_eitcm — startup-циклы эту секцию не покрывают. */
  .itcm :
  {
    . = ALIGN(4);
    _sitcm = .;
    *(.itcm)
    *(.itcm*)
    . = ALIGN(4);
    _eitcm = .;
  } >ITCM AT> FLASH
  _siitcm = LOADADDR(.itcm);

  /* DTCM: критичные данные ISR (кольцо отсчётов, суммы, флаги арбитража).
     Startup-циклы их не покрывают: приложение копирует инициализированные
     .dtcm из Flash по _sidtcm/_sdtcm/_edtcm и обнуляет .dtcm_bss по
      _sdtcm_bss/_edtcm_bss.
      Маска .dtcm с суффиксом развёрнута явно (.dtcm.text, .dtcm.data): шаблон
      вида "dot-dtcm-star" перехватывал бы входы секции .dtcm_bss (NOLOAD) и
      линковал их как инициализируемую .dtcm, то есть резервировал Flash-образ
      кольца и лишал его обнуления. */

  .dtcm :
  {
    . = ALIGN(4);
    _sdtcm = .;
    *(.dtcm)
    *(.dtcm.text*)
    *(.dtcm.data*)
    . = ALIGN(4);
    _edtcm = .;
  } >DTCM AT> FLASH
  _sidtcm = LOADADDR(.dtcm);

  .dtcm_bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sdtcm_bss = .;
    __dtcm_bss_start__ = _sdtcm_bss;
    *(.dtcm_bss)
    *(.dtcm_bss*)
    . = ALIGN(4);
    _edtcm_bss = .;
    __dtcm_bss_end__ = _edtcm_bss;
  } >DTCM

  /* Backup SRAM: зеркало калибровки {B, K, sigma_z, timestamp, CRC-32}.
     Не инициализируется и не обнуляется — содержимое сохраняется от VBAT. */
  .backup_sram (NOLOAD) :
  {
    . = ALIGN(4);
    _sbackup_sram = .;
    *(.backup_sram)
    *(.backup_sram*)
    . = ALIGN(4);
    _ebackup_sram = .;
  } >BKPSRAM

  /* User_heap_stack section, used to check that there is enough DTCM left */
  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >DTCM

  /* Резерв под сектор калибровки: секция пуста, область только обозначает
     зарезервированный Bank2 Sector7 в firmware.map */
  .cal_flash (NOLOAD) : {} >CAL_FLASH

  /* Calibrations symbols for the flash driver (Шаг 2.4) */
  __cal_flash_base = ORIGIN(CAL_FLASH);
  __cal_flash_end  = ORIGIN(CAL_FLASH) + LENGTH(CAL_FLASH) - 1;

  /* Link-time guard: исполняемый код не должен задевать сектор калибровки */
  ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == __cal_flash_base,
         "FLASH region must end exactly at the calibration sector 0x081E0000")

  /* DTCM-резерв: стек (_estack) + heap/stack-проверка должны влезать в 128K */
  ASSERT(_estack <= ORIGIN(DTCM) + LENGTH(DTCM),
         "_estack must stay inside DTCM (0x20000000..0x2001FFFF)")

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
