// fpga/src/spi_slave.sv
// Mode-0 slave, 8-bit frames, ONE-BYTE PIPELINED read: frame N shifts out the byte addressed
// by frame N-1 (next_addr_q) - Mode 0 puts MOSI[7:5] and MISO[7:5] on the same SCK edges, so
// the current address is not decodable before MISO must be driven. CONTROL is write-only.
// Pins (HARDWARE_CONNECTIONS 1): SCK PA5, MOSI PA7, CSN PA4, MISO PA6 -> MCU SPI1 master.
// Key: 4 frames @ 8 MHz = 4.0 us vs the 5.12 us RDY pulse (Doc 03 5); SCK half-period 62.5 ns
// = 6.25 clk_100 -> the 2-clk-delayed strobes keep >= 4 clk margin (hard ceiling ~12 MHz SCK).
// Gotcha: at the 8th SCK rise mosi_next[7:5] is ALREADY the frame address; only payload bit0
// arrives on that edge. A discarded frame must NOT move next_addr_q, or the byte stream skews.

`default_nettype none

module spi_slave (
    input  logic clk,                   // 100 MHz
    input  logic rst_n,                 // synchronous, active-low
    input  logic sck,                   // async from MCU PA5
    input  logic mosi,                  // async from MCU PA7
    input  logic csn,                   // async from MCU PA4, active low
    output logic miso,                  // to MCU PA6
    input  logic [31:0] shadow_in,      // shadow_rdy.shadow (completed period)
    input  logic pending_in,            // STATUS bit0
    input  logic pll_lock_in,           // STATUS bit1
    input  logic sat_fault_in,          // STATUS bit2
    input  logic [15:0] diag_edges_in,  // comp_sync.diag_edges (last completed period)
    output logic clr_pending            // 1-clk pulse to shadow_rdy
);

    // -------- async inputs: 2 FF each, FF1 never read (as in comp_sync) --------
    logic sck_ff1_q,  sck_sync_q,  sck_prev_q;
    logic mosi_ff1_q, mosi_sync_q;
    logic csn_ff1_q,  csn_sync_q,  csn_prev_q;

    always @(posedge clk) begin
        sck_ff1_q   <= sck;
        sck_sync_q  <= sck_ff1_q;
        sck_prev_q  <= sck_sync_q;
        mosi_ff1_q  <= mosi;
        mosi_sync_q <= mosi_ff1_q;   // MCU changes MOSI at SCK fall -> settled when the
                                     // delayed (2 clk) SCK-rise strobe samples it
        csn_ff1_q   <= csn;
        csn_sync_q  <= csn_ff1_q;
        csn_prev_q  <= csn_sync_q;
    end

    wire sck_rise =   (sck_sync_q & ~sck_prev_q);
    wire sck_fall = (~sck_sync_q  &  sck_prev_q);
    wire csn_fall = (~csn_sync_q  &  csn_prev_q);

    // -------- frame state -----------------------------------------------------------
    logic [7:0] mosi_q;               // shifts left: once 8 bits are in, [7]=b7 ... [0]=b0
    logic [7:0] miso_q;               // pipeline byte shifted out by this frame
    logic [2:0] bit_cnt_q;            // SCK rises captured in this frame (0..7)
    logic       frame_done_q;         // 8 bits in, CSN still low: ignore further rises
    logic [2:0] next_addr_q;          // address latched at END of the previous frame
    logic       clr_pulse_q;

    wire [7:0] mosi_next     = {mosi_q[6:0], mosi_sync_q};  // mosi_q after this SCK rise
    wire [2:0] complete_addr = mosi_next[7:5];              // valid when bit_cnt_q == 7
    wire last_bit            = (bit_cnt_q == 3'd7);

    // -------- register map (Doc 03 section 4) ---------------------------------------
    wire [7:0] status_byte = {5'b00000, sat_fault_in, pll_lock_in, pending_in};
    wire [7:0] diag_byte   = (diag_edges_in > 16'h00FF) ? 8'hFF : diag_edges_in[7:0];

    wire [7:0] read_byte =
        (next_addr_q == 3'b001) ? status_byte       :  // STATUS
        (next_addr_q == 3'b011) ? diag_byte         :  // DIAG (EDGES)
        (next_addr_q == 3'b100) ? shadow_in[7:0]    :  // DATA_LO
        (next_addr_q == 3'b101) ? shadow_in[15:8]   :  // DATA_MID
        (next_addr_q == 3'b110) ? shadow_in[23:16]  :  // DATA_HI
        (next_addr_q == 3'b111) ? shadow_in[31:24]  :  // DATA_TOP
                                  8'h00;               // 0b000 reserved + 0b010 CONTROL (W)

    assign clr_pending = clr_pulse_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            mosi_q       <= 8'd0;
            miso_q       <= 8'h00;
            bit_cnt_q    <= 3'd0;
            frame_done_q <= 1'b0;
            next_addr_q  <= 3'b000;
            clr_pulse_q  <= 1'b0;
        end else begin
            clr_pulse_q <= 1'b0;                     // default: pulse is exactly 1 clk

            if (csn_fall) begin                      // frame start: load pipeline byte
                miso_q       <= read_byte;
                bit_cnt_q    <= 3'd0;
                frame_done_q <= 1'b0;
            end else if (csn_sync_q) begin           // idle / mid-frame deassert: discard
                miso_q       <= 8'h00;
                mosi_q       <= 8'd0;
                bit_cnt_q    <= 3'd0;
                frame_done_q <= 1'b0;
            end else if (sck_rise && !frame_done_q) begin
                mosi_q    <= mosi_next;
                bit_cnt_q <= bit_cnt_q + 3'd1;       // 8th rise wraps 7 -> 0, frame_done_q
                if (last_bit) begin                  // blocks extra SCK cycles after byte 8
                    frame_done_q <= 1'b1;
                    next_addr_q  <= complete_addr;   // primes the NEXT frame's MISO byte
                    if (complete_addr == 3'b010 && mosi_next[0]) begin
                        clr_pulse_q <= 1'b1;         // CONTROL.CLR_PENDING write accepted
                    end
                end
            end else if (sck_fall) begin
                miso_q <= {miso_q[6:0], 1'b0};       // MSB first, trailing 0s after byte 8
            end
        end
    end

    assign miso = csn_sync_q ? 1'b0 : miso_q[7];

endmodule

`default_nettype wire