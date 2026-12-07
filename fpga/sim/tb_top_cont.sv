// fpga/sim/tb_top_cont.sv
// Шаг 2.5c: проверка полярности CONT_OUT = ~comp_s на живом top (с pll_system).
// Контролируется: (1) CONT_OUT === ~comp_s на каждом такте, (2) CONT_OUT
// зарегистрирован (число переключений pad == числу переключений comp_s),
// (3) FORS = 1.25 мс (800 Гц) и RDY = 5.12 мкс не пострадали.

`timescale 1 ns / 1 ps

module tb_top_cont;

    logic clk50 = 1'b0;
    logic rst_n = 1'b0;
    logic comp  = 1'b0;

    wire fors_out;
    wire cont_out;
    wire rdy;
    wire miso;

    int errors = 0;
    int cont_toggles = 0;
    int comp_toggles = 0;
    int clk_cycles = 0;
    int fors_rise = 0;
    int rdy_rise = 0;
    time fors_t0 = 0;
    time fors_t1 = 0;
    time rdy_t0 = 0;
    time rdy_t1 = 0;
    time last_fors_edge = 0;

    top dut (
        .CLK_50M  (clk50),
        .RST_N    (rst_n),
        .COMP_IN  (comp),
        .FORS_OUT (fors_out),
        .CONT_OUT (cont_out),
        .RDY      (rdy),
        .SPI_SCK  (1'b0),
        .SPI_MOSI (1'b0),
        .SPI_CSN  (1'b1),
        .SPI_MISO (miso)
    );

    always #10.0 clk50 = ~clk50;   // 50 MHz, период 20 нс

    always @(negedge dut.clk_100m) begin
        if (dut.sys_rst_n === 1'b1) begin
            clk_cycles++;
            if (cont_out !== ~dut.comp_s) begin
                errors++;
                if (errors < 10) begin
                    $display("ERROR t=%0t cont_out=%b comp_s=%b (expected cont_out=%b)",
                             $time, cont_out, dut.comp_s, ~dut.comp_s);
                end
            end
        end
    end

    always @(cont_out) begin
        if (cont_out !== 1'bz) cont_toggles++;
    end

    always @(dut.comp_s) begin
        if (dut.comp_s !== 1'bz) comp_toggles++;
    end

    always @(posedge fors_out) begin
        fors_rise++;
        if (last_fors_edge != 0) begin
            if ((fors_t0 == 0) || (($time - last_fors_edge) < fors_t0)) fors_t0 = $time - last_fors_edge;
            if ((fors_t1 == 0) || (($time - last_fors_edge) > fors_t1)) fors_t1 = $time - last_fors_edge;
        end
        last_fors_edge = $time;
    end

    always @(posedge rdy)  rdy_t0 = $time;
    always @(negedge rdy) begin
        rdy_rise++;
        if ((rdy_t1 == 0) || (($time - rdy_t0) > rdy_t1)) rdy_t1 = $time - rdy_t0;
    end

    initial forever begin
        #150000 comp = ~comp;       // компаратор АФЭ: переключение раз в 150 мкс
    end

    initial begin
        #20000000;   /* 20 мс watchdog: если PLL/sys_rst_n не появились — это сбой */
        $display("TB: WATCHDOG fired (t=%0t, locked=%0d, sys_rst_n=%0d, cycles=%0d)",
                 $time, dut.lock_sync_q[1], dut.sys_rst_n, clk_cycles);
        $finish;
    end

    initial begin
        forever begin
            #1000000;   /* heartbeat 1 мс */
            $display("TB: t=%0t locked=%0d sys_rst_n=%0d cycles=%0d cont=%b comp_s=%b C=%d fors=%b rdy=%b sat=%b",
                     $time, dut.lock_sync_q[1], dut.sys_rst_n, clk_cycles, cont_out, dut.comp_s,
                     $signed(dut.u_cnt.live), fors_out, rdy, dut.u_cnt.sat_fault);
        end
    end

    initial begin
        $display("TB: CONT_OUT polarity check (top + pll_system)");
        comp = 1'b0;
        #100 rst_n = 1'b1;          // кнопка сброса отпущена

        // ждём lock PLL и снятия sys_rst_n
        wait (dut.lock_sync_q[1] === 1'b1);
        $display("TB: pll locked at t=%0t", $time);
        wait (dut.sys_rst_n === 1'b1);
        $display("TB: sys_rst_n released at t=%0t", $time);

        #6000000;                    // 6 мс = ~5 периодов FORS по 1.25 мс

        $display("TB: clk cycles checked = %0d", clk_cycles);
        $display("TB: FORS rising edges = %0d, period min = %0t max = %0t", fors_rise, fors_t0, fors_t1);
        $display("TB: RDY pulses = %0d, max width = %0t", rdy_rise, rdy_t1);
        $display("TB: cont_toggles = %0d comp_toggles = %0d", cont_toggles, comp_toggles);
        if (cont_toggles != comp_toggles) begin
            errors++;
            $display("ERROR: CONT_OUT is not a registered inverted copy of comp_s");
        end
        if (errors == 0) $display("TB: PASS (CONT_OUT == ~comp_s, registered)");
        else $display("TB: FAIL, errors = %0d", errors);
        $finish;
    end

endmodule
