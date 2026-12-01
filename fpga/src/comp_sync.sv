// fpga/src/comp_sync.sv
// 2-FF COMP synchronizer + 16-bit saturating rising-edge counter (DIAG/EDGES).
// Key: edges over the LAST completed 125,000-tick (1.25 ms) period; healthy AFE
// caps at 62,500 (50% duty) << 16'hFFFF -> saturation = oscillation, not overflow.
// Gotcha: sync chain stays un-reset - only the DIAG registers see rst_n.

`default_nettype none

module comp_sync (
    input  logic clk,              // 100 MHz
    input  logic rst_n,            // synchronous, active-low
    input  logic comp_in,          // async from AD8561ANZ comparator
    input  logic tick_start,       // 1-cycle pulse at FORS rising edge
    output logic comp_s,           // synchronized COMP (clk domain)
    output logic [15:0] diag_edges // COMP rising-edge count of the LAST completed period
);

    logic [15:0] toggle_count_q;
    logic [15:0] diag_q;           // last completed period, presented to SPI DIAG
    logic        ff1_q;            // metastable-catching stage, never read
    logic        ff2_q;
    logic        prev_q;

    wire rising          = ff2_q & ~prev_q;
    wire count_saturated = (toggle_count_q == 16'hFFFF);

    always @(posedge clk) begin
        ff1_q  <= comp_in;
        ff2_q  <= ff1_q;
        prev_q <= ff2_q;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            toggle_count_q <= 16'd0;
            diag_q         <= 16'd0;
        end else begin
            if (tick_start) begin
                diag_q         <= toggle_count_q;
                toggle_count_q <= 16'd0;
            end else if (rising && !count_saturated) begin
                toggle_count_q <= toggle_count_q + 16'd1;
            end
        end
    end

    assign comp_s     = ff2_q;
    assign diag_edges = diag_q;

endmodule

`default_nettype wire