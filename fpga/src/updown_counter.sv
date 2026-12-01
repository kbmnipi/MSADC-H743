// fpga/src/updown_counter.sv
// 32-bit two's-complement C: +1 while comp_s (+Uref applied), -1 otherwise.
// Key: 125,000-tick (1.25 ms) period -> |C| <= 125,000 << 2^31; no overflow.
// tick_start clears instead of counting -> 124,999 updates/period; the fixed
// 1-count bias is removed by zero tare (Doc 02).
// Gotcha: one step latches AND clears c_q - splitting it loses/doubles the
// boundary count. sat_fault: |C| > 120,000 for 8 periods (~10 ms, Doc 03 2.6).

`default_nettype none

module updown_counter (
    input  logic clk,           // 100 MHz
    input  logic rst_n,         // synchronous, active-low
    input  logic comp_s,        // synchronized COMP (1 = +Uref applied)
    input  logic tick_start,    // 1-cycle pulse at FORS rising edge
    output logic [31:0] shadow, // value latched at tick_start (completed period)
    output logic [31:0] live,   // current running value
    output logic sat_fault      // sticky: |C| > 120,000 for 8 consecutive periods
);

    localparam logic [31:0] SAT_LIMIT = 32'd120000;
    localparam logic [3:0]  SAT_PERIODS = 4'd8;

    logic [31:0] c_q;
    logic [31:0] shadow_q;
    logic [3:0]  run_len_q;
    logic        sat_q;

    wire [31:0] c_mag     = c_q[31] ? (~c_q + 32'd1) : c_q; // |C|, INT32_MIN unreachable
    wire        over_sat  = (c_mag > SAT_LIMIT);

    always @(posedge clk) begin
        if (!rst_n) begin
            c_q      <= 32'd0;
            shadow_q <= 32'd0;
            run_len_q <= 4'd0;
            sat_q    <= 1'b0;
        end else if (tick_start) begin
            shadow_q <= c_q;
            c_q      <= 32'd0;
            if (over_sat) begin
                if (run_len_q >= (SAT_PERIODS - 4'd1)) sat_q <= 1'b1;
                else run_len_q <= run_len_q + 4'd1;
            end else begin
                run_len_q <= 4'd0;
            end
        end else begin
            c_q <= c_q + (comp_s ? 32'd1 : -32'd1);
        end
    end

    assign shadow    = shadow_q;
    assign live      = c_q;
    assign sat_fault = sat_q;

endmodule

`default_nettype wire