`timescale 1ns / 1ps
// Door FSM: CLOSED -> OPENING -> OPEN (hold timer) -> CLOSING -> CLOSED
// door_closed is the INTERLOCK: the car may only move while it is 1.
//   open_cmd    (level): somebody wants the door open (stop here, door-open button,
//                        overload, or fire recall at floor 0). In OPEN it restarts the
//                        hold timer; in CLOSING it reverses the door to OPENING.
//   force_close (level): fire recall away from floor 0: close the door now, even if it is
//                        OPENING or OPEN. Never active together with open_cmd.
// Encoding (shared context, Section 2): 00 closed, 01 opening, 10 open, 11 closing.
module door_fsm #(
    parameter DOOR_MOVE_TICKS = 50_000_000   // clock ticks to open or to close the door
)(
    input         clk,
    input         rst,                       // synchronous, active-high
    input         open_cmd,
    input         force_close,
    input  [31:0] door_hold_ticks,           // ticks the door stays open (0 behaves as 1)
    output [1:0]  state_out,
    output        door_closed
);
    localparam CLOSED  = 2'b00,
               OPENING = 2'b01,
               OPEN    = 2'b10,
               CLOSING = 2'b11;

    reg [1:0]  state = CLOSED;
    reg [1:0]  next;
    reg [31:0] cnt = 32'd0;                  // one timer shared by OPENING / OPEN / CLOSING

    wire move_done = (cnt + 32'd1 >= DOOR_MOVE_TICKS);
    wire hold_done = (cnt + 32'd1 >= door_hold_ticks);

    // 1. State register
    always @(posedge clk) begin
        if (rst) state <= CLOSED;
        else     state <= next;
    end

    // 2. Next-state logic
    always @(*) begin
        next = state;
        case (state)
            CLOSED:  if (open_cmd) next = OPENING;
            OPENING: if (force_close)     next = CLOSING;
                     else if (move_done)  next = OPEN;
            OPEN:    if (open_cmd) next = OPEN;                 // hold: timer is restarted below
                     else if (force_close || hold_done) next = CLOSING;
            CLOSING: if (open_cmd)        next = OPENING;       // reopen: new call, button, overload, fire at 0
                     else if (move_done)  next = CLOSED;
            default: next = CLOSED;
        endcase
    end

    // 3. Timer: restarts on every state change and while open_cmd holds the door open
    always @(posedge clk) begin
        if (rst)                              cnt <= 32'd0;
        else if (next != state)               cnt <= 32'd0;
        else if (state == OPEN && open_cmd)   cnt <= 32'd0;     // door-open button resets the hold timer
        else                                  cnt <= cnt + 32'd1;
    end

    assign state_out   = state;
    assign door_closed = (state == CLOSED);
endmodule
