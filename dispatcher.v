// -----------------------------------------------------------------------------
// dispatcher - one hallway call in, one assignment out
//
// Ports and rules exactly as agreed in elevator_shared_context.md Section 6.
// Purely combinational: call_valid is a one-cycle strobe, so every output is
// valid for that cycle and the top level routes assign_index into the chosen
// req_memory through the set mux.
//
// Rules, in order:
//   1. A call already pending in either car is ignored (de-duplication).
//   2. A car that is out of service is skipped. Both out of service -> drop the
//      call and pulse `dropped` for one cycle.
//   3. Prefer the nearest idle car.
//   4. Otherwise prefer the car already heading towards the floor in the same
//      direction with the floor still ahead.
//   5. Otherwise prefer the car with the lower stop count.
//   6. Every remaining tie goes to car 0, deterministically.
//
// Calls that cannot exist (down at floor 0, up at floor 7) are never assigned.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module dispatcher (
    input  wire        call_valid,
    input  wire [2:0]  call_floor,
    input  wire        call_dir,        // 1 = up, 0 = down

    input  wire [2:0]  c0_floor,
    input  wire [2:0]  c1_floor,
    input  wire [1:0]  c0_dir,
    input  wire [1:0]  c1_dir,
    input  wire [4:0]  c0_count,
    input  wire [4:0]  c1_count,
    input  wire        c0_oos,
    input  wire        c1_oos,
    input  wire [15:0] hall_pending_any,

    output reg         assign_valid,
    output reg         assign_car,
    output reg  [4:0]  assign_index,
    output reg         dropped
);

    localparam DIR_IDLE = 2'b00;
    localparam DIR_UP   = 2'b01;
    localparam DIR_DOWN = 2'b10;

    // index of this call in the 16-bit hallway layout
    wire [4:0] dup_index = call_dir ? {2'b00, call_floor}
                                    : (5'd8 + {2'b00, call_floor});

    // floor 0 has no down call, floor 7 has no up call
    wire illegal = (!call_dir && (call_floor == 3'd0)) ||
                   ( call_dir && (call_floor == 3'd7));

    wire [2:0] d0 = (c0_floor > call_floor) ? (c0_floor - call_floor)
                                            : (call_floor - c0_floor);
    wire [2:0] d1 = (c1_floor > call_floor) ? (c1_floor - call_floor)
                                            : (call_floor - c1_floor);

    wire idle0 = (c0_dir == DIR_IDLE);
    wire idle1 = (c1_dir == DIR_IDLE);

    // travelling in the call's direction with the call not yet passed
    wire path0 = call_dir ? ((c0_dir == DIR_UP)   && (c0_floor <= call_floor))
                          : ((c0_dir == DIR_DOWN) && (c0_floor >= call_floor));
    wire path1 = call_dir ? ((c1_dir == DIR_UP)   && (c1_floor <= call_floor))
                          : ((c1_dir == DIR_DOWN) && (c1_floor >= call_floor));

    always @* begin
        assign_valid = 1'b0;
        assign_car   = 1'b0;
        assign_index = dup_index;
        dropped      = 1'b0;

        if (call_valid && !illegal) begin
            if (!hall_pending_any[dup_index]) begin            // rule 1
                if (c0_oos && c1_oos) begin                    // rule 2
                    dropped = 1'b1;
                end else if (c0_oos) begin
                    assign_valid = 1'b1; assign_car = 1'b1;
                end else if (c1_oos) begin
                    assign_valid = 1'b1; assign_car = 1'b0;
                end else if (idle0 && idle1) begin              // rule 3
                    assign_valid = 1'b1;
                    assign_car   = (d1 < d0) ? 1'b1 : 1'b0;     // rule 6
                end else if (idle0) begin
                    assign_valid = 1'b1; assign_car = 1'b0;
                end else if (idle1) begin
                    assign_valid = 1'b1; assign_car = 1'b1;
                end else if (path0 && !path1) begin             // rule 4
                    assign_valid = 1'b1; assign_car = 1'b0;
                end else if (!path0 && path1) begin
                    assign_valid = 1'b1; assign_car = 1'b1;
                end else if (path0 && path1) begin
                    assign_valid = 1'b1;
                    assign_car   = (d1 < d0) ? 1'b1 : 1'b0;     // nearer, then car 0
                end else begin                                  // rule 5
                    assign_valid = 1'b1;
                    assign_car   = (c1_count < c0_count) ? 1'b1 : 1'b0;
                end
            end
        end
    end

endmodule
