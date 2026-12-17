`timescale 1ns/1ps
// Wait-time statistics for hallway calls (timing-friendly version).
// 16 wait counters (one per hallway UP/DOWN call), counting milliseconds while the call is
// pending. When a call is served, its wait is added to total_wait, served is incremented
// and max_wait is updated.
//   hall_pending[15:0] : OR of both cars' req_pending[15:0]   (bit i = UP floor i, 8+i = DOWN floor i)
//   hall_cleared[15:0] : OR of both cars' req_clear[15:0]
//
// Same ports and parameter as the original. What changed: the original summed ALL calls finishing in
// one cycle (a chain of 16 adders + comparators = 44 ns path). Now a finishing call only latches its
// wait value and sets a "done" flag; calls are then accounted ONE PER CYCLE through a 2-stage
// pipeline (pick -> accumulate). Several calls served in the same cycle are all still counted; the
// totals just settle up to ~18 cycles later (about 0.2 us at 100 MHz), far below one millisecond.
module stats #(
    parameter CLKS_PER_MS = 100000   // 100 MHz clock; override with a small value in simulation
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,         // stats-clear strobe
    input  wire [15:0] hall_pending,
    input  wire [15:0] hall_cleared,
    output reg  [31:0] served,
    output reg  [31:0] total_wait,    // milliseconds
    output reg  [31:0] max_wait       // milliseconds
);
    // 1 ms prescaler
    reg [31:0] pre;
    wire ms_tick = (pre == CLKS_PER_MS - 1);
    always @(posedge clk) begin
        if (rst || clear || ms_tick) pre <= 32'd0;
        else                         pre <= pre + 32'd1;
    end

    // a served call is a clear pulse on a bit that was pending
    wire [15:0] fin = hall_cleared & hall_pending;

    reg [16*32-1:0] wcnt;            // 16 packed 32-bit wait counters
    reg [16*32-1:0] fval;            // wait value captured when the call finished
    reg [15:0]      done;            // finished calls waiting to be accounted

    // lowest set bit of `done`: {valid, index[3:0]}
    function [4:0] first_set(input [15:0] d);
        integer j;
        begin
            first_set = 5'd0;
            for (j = 15; j >= 0; j = j - 1)
                if (d[j]) first_set = {1'b1, j[3:0]};
        end
    endfunction

    wire [4:0]  pk       = first_set(done);
    wire [15:0] pk_onehot = pk[4] ? (16'd1 << pk[3:0]) : 16'd0;

    reg         sel_valid;           // pipeline stage between "pick" and "accumulate"
    reg [31:0]  sel_val;

    integer k;
    always @(posedge clk) begin
        if (rst || clear) begin
            wcnt       <= {16*32{1'b0}};
            fval       <= {16*32{1'b0}};
            done       <= 16'd0;
            sel_valid  <= 1'b0;
            sel_val    <= 32'd0;
            served     <= 32'd0;
            total_wait <= 32'd0;
            max_wait   <= 32'd0;
        end else begin
            // ---- stage 1: capture finishing calls, reset their counters ----
            for (k = 0; k < 16; k = k + 1) begin
                if (fin[k]) fval[k*32 +: 32] <= wcnt[k*32 +: 32];
                if (fin[k] || !hall_pending[k])
                    wcnt[k*32 +: 32] <= 32'd0;
                else if (ms_tick)
                    wcnt[k*32 +: 32] <= wcnt[k*32 +: 32] + 32'd1;
            end
            // a new finish wins over the pick of the same bit in the same cycle
            done <= (done & ~pk_onehot) | fin;

            // ---- stage 2: pick one finished call ----
            sel_valid <= pk[4];
            if (pk[4]) sel_val <= fval[pk[3:0]*32 +: 32];

            // ---- stage 3: accumulate ----
            if (sel_valid) begin
                served     <= served + 32'd1;
                total_wait <= total_wait + sel_val;
                if (sel_val > max_wait) max_wait <= sel_val;
            end
        end
    end
endmodule
