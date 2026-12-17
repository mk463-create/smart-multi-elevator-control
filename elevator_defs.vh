// Shared conventions for the two-car, eight-floor elevator controller.
// Agreed in elevator_shared_context.md Section 2.
`ifndef ELEVATOR_DEFS_VH
`define ELEVATOR_DEFS_VH

`define N_FLOORS 8
`define FLOOR_W  3

// direction[1:0]
`define DIR_IDLE 2'b00
`define DIR_UP   2'b01
`define DIR_DOWN 2'b10

// door_state[1:0]
`define DOOR_CLOSED  2'b00
`define DOOR_OPENING 2'b01
`define DOOR_OPEN    2'b10
`define DOOR_CLOSING 2'b11

// hallway call direction (single bit)
`define HALL_DOWN 1'b0
`define HALL_UP   1'b1

// request-vector indices
`define IDX_UP(f)    (f)
`define IDX_DOWN(f)  (8 + (f))
`define IDX_INCAR(f) (16 + (f))

`endif
