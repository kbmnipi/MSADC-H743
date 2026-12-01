// fpga/src/fors_generator.sv
// 17-bit modulo-125,000 counter -> 800 Hz FORS (50% duty) + 1-cycle tick_start.
//
// Key: tick_start rises in the SAME cycle as FORS rising edge (shared anchor).
// Reset preloads count_q = 124,999, so the FIRST post-reset cycle is a true tick 0.
// Do NOT replace the lookahead with `if (tick_q) fors_q <= 1` — that delays
// FORS by 1 tick and breaks the anchor and the 50/50 duty split.

`default_nettype none

module fors_generator (
    input  logic clk,        // 100 MHz
    input  logic rst_n,      // synchronous, active-low
    output logic fors_out,   // 800 Hz square -> ADG419 CONT+
    output logic tick_start  // 1-cycle pulse, same cycle as FORS rising edge
);

    localparam logic [16:0] LAST_TICK = 17'd124999;
    localparam logic [16:0] HALF_TICK = 17'd62499;

    logic [16:0] count_q;
    logic        fors_q;
    logic        tick_q;

    wire at_last = (count_q == LAST_TICK);
    wire at_half = (count_q == HALF_TICK);

    always @(posedge clk) begin
        if (!rst_n) begin
            count_q <= LAST_TICK;   // first post-reset cycle = tick 0
            fors_q  <= 1'b0;
            tick_q  <= 1'b0;
        end else begin
            count_q <= at_last ? 17'd0 : count_q + 17'd1;
            tick_q  <= at_last;
            if      (at_last) fors_q <= 1'b1;   // rising edge at tick 0
            else if (at_half) fors_q <= 1'b0;   // falling edge at tick 62,500
        end
    end

    assign fors_out   = fors_q;
    assign tick_start = tick_q;

endmodule

`default_nettype wire