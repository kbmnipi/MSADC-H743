// fpga/src/shadow_rdy.sv
// Latches the completed-period count and arms the RDY stretch for MCU EXTI1 (PA1).
// Key: 10-bit timer loads 10'd512 -> exactly 512 x 10 ns = 5.12 us (Doc 03 5);
// Doc 03 2.4 "9-bit" is a typo - 9 bits hold only 0..511.
// Gotcha: capture updown_counter's `live`, not its `shadow` - both latch on the
// same tick_start edge, so its `shadow` still holds the PREVIOUS period.
// Gotcha: RDY stays LOW during tick_start, HIGH for ticks 1..512, LOW from 513.

`default_nettype none

module shadow_rdy (
    input  logic clk,             // 100 MHz
    input  logic rst_n,           // synchronous, active-low
    input  logic tick_start,      // 1-cycle pulse at FORS rising edge
    input  logic [31:0] shadow_in,// LIVE running value (updown_counter `live`)
    input  logic clr_pending,     // 1-cycle pulse from CONTROL.CLR_PENDING
    output logic [31:0] shadow,   // stable completed-period value -> DATA_*
    output logic pending,         // STATUS.PENDING, sticky until clr_pending
    output logic rdy              // 512-cycle self-clearing pulse
);

    localparam logic [9:0] RDY_TICKS = 10'd512;

    logic [31:0] shadow_q;
    logic        pending_q;
    logic [9:0]  rdy_timer_q;

    wire rdy_on = (rdy_timer_q != 10'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            shadow_q    <= 32'd0;
            pending_q   <= 1'b0;
            rdy_timer_q <= 10'd0;
        end else if (tick_start) begin
            shadow_q    <= shadow_in;
            pending_q   <= 1'b1;
            rdy_timer_q <= RDY_TICKS;
        end else if (clr_pending) begin
            pending_q   <= 1'b0;
            rdy_timer_q <= 10'd0;
        end else if (rdy_timer_q != 10'd0) begin
            rdy_timer_q <= rdy_timer_q - 10'd1;
        end
    end

    assign shadow  = shadow_q;
    assign pending = pending_q;
    assign rdy     = rdy_on;

endmodule

`default_nettype wire
