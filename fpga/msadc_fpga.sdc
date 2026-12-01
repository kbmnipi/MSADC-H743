# ============================================================================
# msadc_fpga.sdc — MSADC-H743, EP4CE6E22C8N, top-level "top"
#
# STEP 1.3: pll_system (ALTPLL) connected. The physical crystal on CLK_50M
# (PIN_25) stays 50 MHz -> create_clock 20.000 ns on the PORT is unchanged;
# derive_pll_clocks creates and constrains the 100 MHz c0 clock (10.000 ns)
# automatically. All core registers are clocked by c0.
# ============================================================================

create_clock -name {CLK_50M} -period 20.000 [get_ports {CLK_50M}]

derive_pll_clocks
derive_clock_uncertainty

# ---------------------------------------------------------------------------
# Asynchronous inputs — each enters the core through a 2-FF synchronizer
# (RST_N -> rst_sync_q[1] and PLL areset; COMP_IN -> comp_sync; SPI_* ->
# 2-FF sync in spi_slave; SPI sampling itself is protocol-bounded by SCK),
# so there is no setup/hold requirement against CLK_50M or c0.
# ---------------------------------------------------------------------------
set_false_path -from [get_ports {RST_N}]
set_false_path -from [get_ports {COMP_IN}]
set_false_path -from [get_ports {SPI_SCK SPI_MOSI SPI_CSN}]
