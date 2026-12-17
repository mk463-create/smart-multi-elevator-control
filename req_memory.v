// -----------------------------------------------------------------------------
// req_memory - one instance per car
//
// Ports and behaviour exactly as agreed in elevator_shared_context.md Section 6.
//
// 24-bit request vector layout:
//   [7:0]   hallway UP call at floor i      -> index i
//   [15:8]  hallway DOWN call at floor i    -> index 8 + i
//   [23:16] in-car destination floor i      -> index 16 + i
//
// Floor 7 never has an UP call and floor 0 never has a DOWN call, so indices 7
// and 8 can never be set.
//
// Set wins over clear for the same bit in the same cycle, otherwise a passenger
// pressing the button exactly as the car serves it would lose the call.
// clear_all (fire, held high for the whole fire) wipes everything and wins over
// a simultaneous set, so calls arriving during a fire disappear immediately.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module req_memory (
    input  wire        clk,
    input  wire        rst,

    input  wire        set_valid,
    input  wire [4:0]  set_index,

    input  wire [23:0] req_clear,
    input  wire        clear_all,

    output reg  [23:0] req_pending,
    output reg  [4:0]  stop_count
);

    reg [23:0] nxt;
    integer    i;

    // ---- next state -------------------------------------------------
    always @* begin
        nxt = req_pending;

        // clear first, then set, so a set in the same cycle survives
        nxt = req_pending & ~req_clear;

        // set (reject the two impossible requests and out-of-range indices)
        if (set_valid && (set_index < 5'd24) &&
            (set_index != 5'd7) && (set_index != 5'd8))
            nxt[set_index] = 1'b1;

        // fire wipes everything
        if (clear_all)
            nxt = 24'd0;
    end

    always @(posedge clk) begin
        if (rst) req_pending <= 24'd0;
        else     req_pending <= nxt;
    end

    // ---- workload for the dispatcher --------------------------------
    always @* begin
        stop_count = 5'd0;
        for (i = 0; i < 24; i = i + 1)
            stop_count = stop_count + {4'd0, req_pending[i]};
    end

endmodule
