# ============================================================================
# msadc_fpga.sdc — MSADC-H743, EP4CE6E22C8N, top-level "top"
#
# Current core clock = CLK_50M STUB (top.sv: clk_100m = CLK_50M, pll stubbed).
# The whole synchronous core runs off this one pin, so a single create_clock
# covers every register. There is no second clock domain until pll_system lands.
# ============================================================================

# ---------------------------------------------------------------------------
# Clock. STEP 1.3: after generating pll_system (50 -> 100 MHz), change the
# period below from 20.000 ns to 10.000 ns (and target pll_system output).
# ---------------------------------------------------------------------------
create_clock -name {CLK_50M} -period 20.000 [get_ports {CLK_50M}]

derive_clock_uncertainty

# ---------------------------------------------------------------------------
# Baseline I/O timing referenced to CLK_50M (on-board stub / short wires).
# External SPI sampling is bounded by the SPI protocol budget, not by these.
# ---------------------------------------------------------------------------
set_input_delay  -clock {CLK_50M} -max 4.000 [remove_from_collection [all_inputs] [get_ports {CLK_50M}]]
set_input_delay  -clock {CLK_50M} -min 0.500 [remove_from_collection [all_inputs] [get_ports {CLK_50M}]]
set_output_delay -clock {CLK_50M} -max 4.000 [all_outputs]
set_output_delay -clock {CLK_50M} -min 0.500 [all_outputs]

# ---------------------------------------------------------------------------
# Asynchronous inputs — each enters the core through a 2-FF synchronizer, so
# there is no setup/hold requirement against CLK_50M. Declare false paths.
#   RST_N                      -> rst_sync_q[1]        (top.sv)
#   COMP_IN                    -> comp_sync ff1_q/ff2_q
#   SPI_SCK / SPI_MOSI / CSN   -> 2-FF sync in spi_slave (core is clk-only,
#                                  sck is resampled as data; protocol-limited)
# ---------------------------------------------------------------------------
set_false_path -from [get_ports {RST_N}]
set_false_path -from [get_ports {COMP_IN}]
set_false_path -from [get_ports {SPI_SCK SPI_MOSI SPI_CSN}]

# ---------------------------------------------------------------------------
# SPI_MISO is a registered output; its real sampling instant is the external
# MCU SCK edge, governed by the Doc-03 §4 exchange budget (<= 6/8 MHz), so it
# is not a hard STA edge. Kept under CLK_50M I/O delays above (no false path).
# ---------------------------------------------------------------------------
