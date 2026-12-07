// fpga/src/top.sv
// ============================================================================
// fpga_top — Mark-Space (US4340883) dual-slope ADC frontend
// Device: Altera Cyclone IV EP4CE6E22C8/C10 (6,272 LE, 1 PLL block)
// Quartus top-level entity: "top"
//
// Module status: [x] fors_generator  [x] comp_sync  [x] updown_counter
//                [x] shadow_rdy      [x] spi_slave  [x] pll_system (ALTPLL)
//
// Alignment rule (Doc 03 §2.1): `tick_start` is the SINGLE anchor shared by the
// FORS rising edge, the counter clear, the shadow capture and RDY arming. All
// five modules are clocked by the same net `clk_100m`, so inter-module skew is
// 0 cycles and routing skew << 10 ns (T_s = 10 ns @ 100 MHz). Do NOT insert
// registers, inverters or retiming logic on any of these nets.
// ============================================================================

`default_nettype none

module top (
    // ---- Board ----
    input  logic CLK_50M,     // 50 MHz crystal on the CPLD board
    input  logic RST_N,       // user reset button, active LOW (async input)

    // ---- Analog front end (AFE) ----
    input  logic COMP_IN,     // AD8561ANZ comparator output (async, single-ended)
    output logic FORS_OUT,    // 800 Hz square, 3.3 V CMOS -> DA17 FORS (X1.1:29)
    output logic CONT_OUT,    // 3.3 V CMOS -> DA18 CONT (X1.1:30) = ~comp_s,
                              // ACTIVE LOW closes DA18 on +Uop (negative feedback)

    // ---- STM32H743 link (docs/HARDWARE_CONNECTIONS.md §1) ----
    output logic RDY,         // -> PA1 / EXTI1 : 512-tick (5.12 us) stretched pulse
    input  logic SPI_SCK,     // <- PA5 (AF5, SPI1), MCU master, Mode 0, <= 8 MHz
    input  logic SPI_MOSI,    // <- PA7 (AF5, SPI1): addr[7:5] + CONTROL payload
    input  logic SPI_CSN,     // <- PA4 (GPIO, soft NSS), active LOW
    output logic SPI_MISO     // -> PA6 (AF5, SPI1)
);

    // ========================================================================
    // 1. Clock — pll_system (ALTPLL, MegaWizard 18.1, fpga/src/pll_system.v):
    //    inclk0 = CLK_50M (50 MHz, PIN_25) -> c0 = clk_100m (100 MHz), locked.
    //    areset is ACTIVE HIGH and must NOT be driven from sys_rst_n: the PLL
    //    would latch itself off (unlocked -> sys_rst_n low -> areset held).
    //    The button (~RST_N) is the only areset source; lock deassert is
    //    caught by lock_sync_q below and resets the core.
    // ========================================================================
    wire clk_100m;
    wire pll_locked;

    pll_system u_pll (
        .areset (~RST_N),
        .inclk0 (CLK_50M),
        .c0     (clk_100m),
        .locked (pll_locked)
    );

    // ========================================================================
    // 2. Reset — async assert / synchronous release (2-FF), qualified by PLL
    //    lock and a short start-up stretch.
    // ========================================================================
    localparam logic [4:0] BOOT_LAST = 5'd15;   // 16 clk: 160 ns @100 MHz
    
    logic [1:0] rst_sync_q  = 2'b00;  // FF[0] may go metastable; only FF[1] used
    logic [1:0] lock_sync_q = 2'b00;  // pll .locked is async to the core clock
    logic [4:0] boot_cnt_q  = 5'd0;

    always @(posedge clk_100m) begin
        rst_sync_q  <= {rst_sync_q[0],  RST_N};
        lock_sync_q <= {lock_sync_q[0], pll_locked};
        if (boot_cnt_q != BOOT_LAST) boot_cnt_q <= boot_cnt_q + 5'd1;
    end

    wire sys_rst_n = rst_sync_q[1] & lock_sync_q[1] & (boot_cnt_q == BOOT_LAST);

    // ========================================================================
    // 3. Inter-module nets
    // ========================================================================
    wire        fors_w;
    wire        tick_start;

    wire        comp_s;
    wire [15:0] diag_edges;

    wire [31:0] live_val;
    wire [31:0] cnt_shadow;
    wire        sat_fault_val;

    wire [31:0] shadow_val;
    wire        pending_val;
    wire        clr_pending_pulse;
    wire        rdy_val;

    // ========================================================================
    // 4. Modules — all five share clk_100m and sys_rst_n
    // ========================================================================

    fors_generator u_fors (
        .clk        (clk_100m),
        .rst_n      (sys_rst_n),
        .fors_out   (fors_w),
        .tick_start (tick_start)
    );

    comp_sync u_comp (
        .clk        (clk_100m),
        .rst_n      (sys_rst_n),
        .comp_in    (COMP_IN),
        .tick_start (tick_start),
        .comp_s     (comp_s),
        .diag_edges (diag_edges)
    );

    // NOTE: .shadow(cnt_shadow) is connected for Signal Tap only. shadow_rdy
    // latches `live` because updown_counter latches `shadow` on the SAME edge,
    // meaning at capture time its shadow still holds the PREVIOUS period.
    updown_counter u_cnt (
        .clk        (clk_100m),
        .rst_n      (sys_rst_n),
        .comp_s     (comp_s),
        .tick_start (tick_start),
        .shadow     (cnt_shadow),
        .live       (live_val),
        .sat_fault  (sat_fault_val)
    );

    shadow_rdy u_shadow (
        .clk        (clk_100m),
        .rst_n      (sys_rst_n),
        .tick_start (tick_start),
        .shadow_in  (live_val),
        .clr_pending(clr_pending_pulse),
        .shadow     (shadow_val),
        .pending    (pending_val),
        .rdy        (rdy_val)
    );

    spi_slave u_spi (
        .clk           (clk_100m),
        .rst_n         (sys_rst_n),
        .sck           (SPI_SCK),
        .mosi          (SPI_MOSI),
        .csn           (SPI_CSN),
        .miso          (SPI_MISO),
        .shadow_in     (shadow_val),
        .pending_in    (pending_val),
        .pll_lock_in   (lock_sync_q[1]),
        .sat_fault_in  (sat_fault_val),
        .diag_edges_in (diag_edges),
        .clr_pending   (clr_pending_pulse)
    );

    // ========================================================================
    // 5. Output pads
    // ========================================================================
    // CONT_OUT = ~comp_s (Step 2.5c). The loop needs the INVERTED copy of the
    // synchronized comparator: DA16.1 integrator is inverting, DA20 feeds its
    // output into the comparator's inverting input (DA20 pin 3), and DA18 (ADG419,
    // pin 6 = IN from CONT_OUT, pin 2 = S1 = -Uop, pin 8 = S2 = +Uop) closes the
    // +Uop / negative-feedback chain when CONT_OUT is ACTIVE LOW. With CONT_OUT =
    // comp_s the loop becomes positive feedback: the comparator latches HIGH, C
    // sticks at +124999 (|C| > 120000 -> sat_fault) - exactly what the Step 2.5c
    // bench log showed (ST = 0x06, C = 124999, SIG = 0). updown_counter keeps
    // counting on comp_s, so the signs of C and K flip with this fix (docs/02 1.2).
    // The pad is driven straight from the comp_s flip-flop, so CONT_OUT stays
    // registered and no extra logic enters the signal path.
    assign FORS_OUT  = fors_w;
    assign CONT_OUT  = ~comp_s;
    assign RDY       = rdy_val;

endmodule

`default_nettype wire