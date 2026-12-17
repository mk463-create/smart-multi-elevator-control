`timescale 1ns / 1ps
// One elevator car (Nadine): SCAN scheduler FSM + movement_unit + door_fsm.
// Ports follow the shared context, Section 6, exactly.
//
// Request layout (Section 2):  req_pending[23:0] = { in_car[7:0], hall_dn[7:0], hall_up[7:0] }
//   req_clear uses the same layout and is a one-clock pulse per bit just served.
//
// Priority of flags: fire > emergency > overload > normal operation.
module elevator_car #(
    parameter DOOR_MOVE_TICKS = 50_000_000   // internal: door opening / closing time (0.5 s at 100 MHz)
)(
    input         clk,
    input         rst,                       // synchronous, active-high
    input  [23:0] req_pending,
    input  [31:0] travel_ticks,              // clocks per floor of travel
    input  [31:0] door_hold_ticks,           // clocks the door stays open
    input         door_open_btn,             // resets the hold timer while high
    input         emergency,                 // freeze movement
    input         overload,                  // keep door open, block movement
    input         fire,                      // recall to floor 0
    output [23:0] req_clear,
    output [2:0]  cur_floor,
    output [1:0]  direction,                 // 00 idle, 01 up, 10 down
    output [1:0]  door_state,                // 00 closed, 01 opening, 10 open, 11 closing
    output        moving                     // high while between floors
);
    localparam S_IDLE = 2'b00, S_UP = 2'b01, S_DOWN = 2'b10;   // same codes as `direction`

    reg  [1:0] state = S_IDLE;
    reg  [1:0] next;
    reg        go, go_up;                    // commands to the movement unit
    wire       door_closed;

    // ---------------- request look-ahead ----------------
    wire [7:0] r_up  = req_pending[7:0];
    wire [7:0] r_dn  = req_pending[15:8];
    wire [7:0] r_car = req_pending[23:16];
    wire [7:0] r_any = r_up | r_dn | r_car;

    wire [3:0] fp1        = {1'b0, cur_floor} + 4'd1;
    wire [7:0] mask_above = 8'hFF << fp1;                        // floors above the car
    wire [7:0] mask_below = (8'd1 << cur_floor) - 8'd1;          // floors below the car
    wire [7:0] here       = 8'd1 << cur_floor;                   // one-hot: this floor
    wire above = |(r_any & mask_above);
    wire below = |(r_any & mask_below);

    // ---------------- which requests does a stop at this floor serve? ----------------
    // in-car bit: always.
    // hall UP  : always, except while heading DOWN with requests still below (served on the way back up).
    // hall DOWN: always, except while heading UP   with requests still above (served on the way back down).
    // A hall call against the direction of travel is therefore served only at the far end of the sweep.
    // An idle car serves everything on its floor.
    wire s_car = |(r_car & here);
    wire s_up  = |(r_up  & here) & ~((state == S_DOWN) & below);
    wire s_dn  = |(r_dn  & here) & ~((state == S_UP)   & above);
    wire [23:0] serve = { s_car ? here : 8'd0,
                          s_dn  ? here : 8'd0,
                          s_up  ? here : 8'd0 };
    wire any_serve = s_car | s_up | s_dn;

    // ---------------- flags and door commands ----------------
    wire at_floor0   = (cur_floor == 3'd0);
    wire want_open   = any_serve | door_open_btn | overload;           // normal operation
    wire open_cmd    = ~moving & (fire ? at_floor0 : want_open);       // door never opens while moving
    wire force_close = fire & ~at_floor0;                              // recall: close first, then leave
    wire at_rest     = ~moving & door_closed;
    wire freeze      = emergency & ~fire;                              // fire overrides emergency

    // ---------------- sub-blocks ----------------
    movement_unit mu (
        .clk(clk), .rst(rst),
        .go(go), .go_up(go_up), .freeze(freeze), .travel_ticks(travel_ticks),
        .floor(cur_floor), .moving(moving)
    );

    door_fsm #(.DOOR_MOVE_TICKS(DOOR_MOVE_TICKS)) df (
        .clk(clk), .rst(rst),
        .open_cmd(open_cmd), .force_close(force_close),
        .door_hold_ticks(door_hold_ticks),
        .state_out(door_state), .door_closed(door_closed)
    );

    // ---------------- 1. scheduler state register ----------------
    always @(posedge clk) begin
        if (rst) state <= S_IDLE;
        else     state <= next;
    end

    // ---------------- 2. scheduler next-state logic (SCAN + fire recall) ----------------
    // A decision is made only when the car is at rest at a floor with the door CLOSED.
    // go is high for ONE clock: the movement unit then sets moving, so at_rest drops.
    always @(*) begin
        next  = state;
        go    = 1'b0;
        go_up = 1'b0;
        if (fire) begin
            // recall: ignore req_pending, finish the step in progress, head down, stop at floor 0
            if (at_floor0)    next = S_IDLE;
            else if (at_rest) begin next = S_DOWN; go = 1'b1; end
        end else if (at_rest && !want_open && !freeze) begin
            case (state)
                S_IDLE: begin
                    if (above)      begin next = S_UP;   go = 1'b1; go_up = 1'b1; end
                    else if (below) begin next = S_DOWN; go = 1'b1;                end
                end
                S_UP: begin
                    if (above)      begin                go = 1'b1; go_up = 1'b1; end   // keep going
                    else if (below) begin next = S_DOWN; go = 1'b1;                end   // reverse
                    else                  next = S_IDLE;                                 // nothing left
                end
                S_DOWN: begin
                    if (below)      begin                go = 1'b1;                end   // keep going
                    else if (above) begin next = S_UP;   go = 1'b1; go_up = 1'b1; end   // reverse
                    else                  next = S_IDLE;
                end
                default: next = S_IDLE;
            endcase
        end
    end

    // ---------------- 3. outputs ----------------
    assign direction = state;
    // One-clock pulse per served bit: the request memory clears the bit on the next edge, so
    // `serve` is back to 0 one clock later. Nothing is cleared during fire (requests are ignored).
    assign req_clear = (moving | fire) ? 24'd0 : serve;
endmodule
