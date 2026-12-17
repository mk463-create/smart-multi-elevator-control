`timescale 1ns/1ps
// 16-bit Fibonacci LFSR, x^16 + x^14 + x^13 + x^11 + 1 (maximal length, period 65535).
// Shifts left every clock; taps are bits 15, 13, 12, 10. The all-zero state is a lock-up
// state, so a zero seed is rejected and the register can never reach zero.
module lfsr16 #(
    parameter [15:0] DEFAULT_SEED = 16'hACE1
) (
    input  wire        clk,
    input  wire        rst,        // synchronous, active-high
    input  wire        seed_load,  // one-cycle pulse: load `seed` (ignored if seed == 0)
    input  wire [15:0] seed,
    output reg  [15:0] q
);
    wire fb = q[15] ^ q[13] ^ q[12] ^ q[10];

    always @(posedge clk) begin
        if (rst)
            q <= DEFAULT_SEED;
        else if (seed_load && seed != 16'd0)
            q <= seed;
        else
            q <= {q[14:0], fb};
    end
endmodule
