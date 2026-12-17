// -----------------------------------------------------------------------------
// elevator_system - fabric core: 2 cars, 2 request memories, dispatcher, safety
//
// This file is the integration reference for elevator_shared_context.md
// Section 6. It contains the wiring that Mridhula's top level needs:
//
//   * the call arbiter (dashboard hallway call wins over the traffic generator)
//   * the set mux that routes dispatcher assignments and in-car calls into the
//     two request memories
//   * the sticky "call dropped" event bit for EVENTS[0]
//
// Mridhula adds axi_regs, traffic_gen and stats around it (see
// docs/handoff_notes.md for the register map and where to hook the stats).
//
// Call inputs are one-cycle strobes, because the AXI strobes self-clear.
// The hallway call is held for two cycles internally so that a dashboard in-car
// call and a dispatcher assignment that land on the same clock cannot lose a
// hallway call (the set mux has one port per memory, as agreed).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`include "elevator_defs.vh"

module elevator_system (
    input  wire        clk,
    input  wire        rst,

    // ---- call arbiter inputs (from axi_regs) ---------------------------
    input  wire        dash_call_valid,     // CALL_IN[8] strobe
    input  wire [2:0]  dash_call_floor,     // CALL_IN[2:0]
    input  wire        dash_call_dir,       // CALL_IN[3], 1 = up
    input  wire        dash_call_type,      // CALL_IN[4], 0 = hall, 1 = in-car
    input  wire        dash_call_car,       // CALL_IN[5], in-car only

    // ---- traffic generator (hallway calls only) -------------------------
    input  wire        traffic_call_valid,
    input  wire [2:0]  traffic_call_floor,
    input  wire        traffic_call_dir,

    // ---- control and timing (from CTRL / timing registers) --------------
    input  wire [1:0]  emergency_in,
    input  wire [1:0]  overload_in,
    input  wire        fire_in,
    input  wire [1:0]  door_open_btn,
    input  wire [31:0] travel_ticks,
    input  wire [31:0] door_hold_ticks,

    // ---- event register control -----------------------------------------
    input  wire        events_clear,

    // ---- telemetry for the AXI status registers --------------------------
    output wire [2:0]  c0_floor,
    output wire [2:0]  c1_floor,
    output wire [1:0]  c0_dir,
    output wire [1:0]  c1_dir,
    output wire [1:0]  c0_door_state,
    output wire [1:0]  c1_door_state,
    output wire        c0_moving,
    output wire        c1_moving,
    output wire [23:0] c0_pending,
    output wire [23:0] c1_pending,
    output wire [4:0]  c0_count,
    output wire [4:0]  c1_count,
    output wire [15:0] hall_pending,       // OR of both memories, for stats
    output wire [15:0] hall_cleared,       // OR of both req_clear[15:0], for stats
    output wire [1:0]  out_of_service,
    output wire        dropped,            // one-cycle pulse
    output wire        dropped_sticky,     // EVENTS[0]
    output wire        fire
);

    // ---- internal nets ---------------------------------------------------
    wire [23:0] c0_clear, c1_clear;
    wire        asg_valid, asg_car;
    wire [4:0]  asg_index;

    wire [1:0]  emergency, overload;
    wire        clear_all;

    wire        set0_valid, set1_valid;
    wire [4:0]  set0_index, set1_index;

    // ---- call arbiter ----------------------------------------------------
    wire       dash_hall   = dash_call_valid && !dash_call_type;
    wire       hall_now    = fire_in ? 1'b0 : (dash_hall ? 1'b1 : traffic_call_valid);
    wire [2:0] hall_floor  = dash_hall ? dash_call_floor : traffic_call_floor;
    wire       hall_dir    = dash_hall ? dash_call_dir   : traffic_call_dir;

    // hold the hallway call one extra cycle (see header comment)
    reg        hall_hold_valid;
    reg [2:0]  hall_hold_floor;
    reg        hall_hold_dir;

    always @(posedge clk) begin
        if (rst) begin
            hall_hold_valid <= 1'b0;
            hall_hold_floor <= 3'd0;
            hall_hold_dir   <= 1'b0;
        end else begin
            hall_hold_valid <= hall_now;
            if (hall_now) begin
                hall_hold_floor <= hall_floor;
                hall_hold_dir   <= hall_dir;
            end
        end
    end

    wire       call_valid = hall_now | hall_hold_valid;
    wire [2:0] call_floor = hall_now ? hall_floor : hall_hold_floor;
    wire       call_dir   = hall_now ? hall_dir   : hall_hold_dir;

    // dashboard in-car call goes straight to the selected memory
    wire       incar_valid = dash_call_valid && dash_call_type && !fire_in;
    wire [4:0] incar_index = 5'd16 + {2'b00, dash_call_floor};

    // ---- set mux ---------------------------------------------------------
    // in-car call wins a same-cycle collision; the hallway call retries on the
    // next cycle through hall_hold_valid
    assign set0_valid = (incar_valid && !dash_call_car) || (asg_valid && !asg_car);
    assign set0_index = (incar_valid && !dash_call_car) ? incar_index : asg_index;
    assign set1_valid = (incar_valid &&  dash_call_car) || (asg_valid &&  asg_car);
    assign set1_index = (incar_valid &&  dash_call_car) ? incar_index : asg_index;

    // ---- safety ----------------------------------------------------------
    safety u_safety (
        .emergency_in   (emergency_in),
        .overload_in    (overload_in),
        .fire_in        (fire_in),
        .emergency      (emergency),
        .overload       (overload),
        .fire           (fire),
        .clear_all      (clear_all),
        .out_of_service (out_of_service)
    );

    // ---- request memories ------------------------------------------------
    req_memory u_mem0 (
        .clk         (clk),
        .rst         (rst),
        .set_valid   (set0_valid),
        .set_index   (set0_index),
        .req_clear   (c0_clear),
        .clear_all   (clear_all),
        .req_pending (c0_pending),
        .stop_count  (c0_count)
    );

    req_memory u_mem1 (
        .clk         (clk),
        .rst         (rst),
        .set_valid   (set1_valid),
        .set_index   (set1_index),
        .req_clear   (c1_clear),
        .clear_all   (clear_all),
        .req_pending (c1_pending),
        .stop_count  (c1_count)
    );

    // ---- dispatcher ------------------------------------------------------
    assign hall_pending = c0_pending[15:0] | c1_pending[15:0];
    assign hall_cleared = c0_clear[15:0]    | c1_clear[15:0];

    dispatcher u_disp (
        .call_valid       (call_valid),
        .call_floor       (call_floor),
        .call_dir         (call_dir),
        .c0_floor         (c0_floor),
        .c1_floor         (c1_floor),
        .c0_dir           (c0_dir),
        .c1_dir           (c1_dir),
        .c0_count         (c0_count),
        .c1_count         (c1_count),
        .c0_oos           (out_of_service[0]),
        .c1_oos           (out_of_service[1]),
        .hall_pending_any (hall_pending),
        .assign_valid     (asg_valid),
        .assign_car       (asg_car),
        .assign_index     (asg_index),
        .dropped          (dropped)
    );

    // ---- cars ------------------------------------------------------------
    elevator_car u_car0 (
        .clk             (clk),
        .rst             (rst),
        .req_pending     (c0_pending),
        .travel_ticks    (travel_ticks),
        .door_hold_ticks (door_hold_ticks),
        .door_open_btn   (door_open_btn[0]),
        .emergency       (emergency[0]),
        .overload        (overload[0]),
        .fire            (fire),
        .req_clear       (c0_clear),
        .cur_floor       (c0_floor),
        .direction       (c0_dir),
        .door_state      (c0_door_state),
        .moving          (c0_moving)
    );

    elevator_car u_car1 (
        .clk             (clk),
        .rst             (rst),
        .req_pending     (c1_pending),
        .travel_ticks    (travel_ticks),
        .door_hold_ticks (door_hold_ticks),
        .door_open_btn   (door_open_btn[1]),
        .emergency       (emergency[1]),
        .overload        (overload[1]),
        .fire            (fire),
        .req_clear       (c1_clear),
        .cur_floor       (c1_floor),
        .direction       (c1_dir),
        .door_state      (c1_door_state),
        .moving          (c1_moving)
    );

    // ---- sticky dropped event (EVENTS[0]) --------------------------------
    reg dropped_sticky_r;

    always @(posedge clk) begin
        if (rst)                dropped_sticky_r <= 1'b0;
        else if (events_clear)  dropped_sticky_r <= 1'b0;
        else if (dropped)       dropped_sticky_r <= 1'b1;
    end

    assign dropped_sticky = dropped_sticky_r;

endmodule
