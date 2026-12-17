`timescale 1ns/1ps
// Top level for the board: AXI-Lite register file + traffic generator + stats around Affan's
// `elevator_system` core (which already contains the call arbiter, dispatcher, safety layer,
// 2 request memories, 2 cars and the sticky "call rejected" event).
// Single clock (s_axi_aclk, 100 MHz from the PS FCLK_CLK0), synchronous active-high core reset.
module elevator_top #(
    parameter CLKS_PER_MS = 100000     // stats prescaler; use a small value in simulation
) (
    input  wire        s_axi_aclk,
    input  wire        s_axi_aresetn,
    input  wire [5:0]  s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output wire        s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [5:0]  s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output wire [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output wire        s_axi_rvalid,
    input  wire        s_axi_rready,
    input  wire        sel_car,        // SW0: 0 = CAR0, 1 = CAR1
    output wire [3:0]  led 
);
    wire clk = s_axi_aclk;

    // ---------------- register file <-> core wires ----------------
    wire        d_valid, d_dir, d_type, d_car;
    wire [2:0]  d_floor;
    wire [1:0]  emergency_in, overload_in, door_open;
    wire        fire_in, auto_traffic, soft_reset, stats_clear, seed_load, events_clear;
    wire [31:0] travel_ticks, door_hold_ticks, traffic_rate;
    wire [15:0] seed, lfsr_value;
    wire [31:0] status_c0, status_c1, served, total_wait, max_wait;

    // core reset: hardware reset or CTRL[8] soft-reset strobe
    reg rst;
    always @(posedge clk) rst <= ~s_axi_aresetn | soft_reset;

    // core outputs
    wire [2:0]  c0_floor, c1_floor;
    wire [1:0]  c0_dir, c1_dir, c0_door, c1_door, oos;
    wire        c0_moving, c1_moving, dropped, dropped_sticky, fire_out;
    wire [23:0] c0_pend, c1_pend;
    wire [4:0]  c0_cnt, c1_cnt;
    wire [15:0] hall_pending, hall_cleared;

    axi_regs u_regs (
        .aclk(clk), .aresetn(s_axi_aresetn),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awvalid(s_axi_awvalid), .s_axi_awready(s_axi_awready),
        .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb), .s_axi_wvalid(s_axi_wvalid),
        .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp), .s_axi_bvalid(s_axi_bvalid),
        .s_axi_bready(s_axi_bready), .s_axi_araddr(s_axi_araddr), .s_axi_arvalid(s_axi_arvalid),
        .s_axi_arready(s_axi_arready), .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp),
        .s_axi_rvalid(s_axi_rvalid), .s_axi_rready(s_axi_rready),
        .call_valid(d_valid), .call_floor(d_floor), .call_dir(d_dir), .call_type(d_type), .call_car(d_car),
        .emergency(emergency_in), .overload(overload_in), .fire(fire_in),
        .door_open(door_open), .auto_traffic(auto_traffic),
        .soft_reset(soft_reset), .stats_clear(stats_clear),
        .travel_ticks(travel_ticks), .door_hold_ticks(door_hold_ticks),
        .traffic_rate(traffic_rate), .seed_load(seed_load), .seed(seed),
        .status_c0(status_c0), .status_c1(status_c1), .pend_c0(c0_pend), .pend_c1(c1_pend),
        .lfsr_value(lfsr_value), .served(served), .total_wait(total_wait), .max_wait(max_wait),
        .dropped_sticky(dropped_sticky), .events_clear(events_clear)
    );

    // ---------------- traffic generator (hallway calls) ----------------
    wire       t_valid, t_dir;
    wire [2:0] t_floor;

    traffic_gen u_traffic (
        .clk(clk), .rst(rst), .enable(auto_traffic), .rate(traffic_rate),
        .seed_load(seed_load), .seed(seed),
        .call_valid(t_valid), .call_floor(t_floor), .call_dir(t_dir), .lfsr_value(lfsr_value)
    );

    // ---------------- Affan's core ----------------
    elevator_system u_core (
        .clk(clk), .rst(rst),
        .dash_call_valid(d_valid), .dash_call_floor(d_floor), .dash_call_dir(d_dir),
        .dash_call_type(d_type), .dash_call_car(d_car),
        .traffic_call_valid(t_valid), .traffic_call_floor(t_floor), .traffic_call_dir(t_dir),
        .emergency_in(emergency_in), .overload_in(overload_in), .fire_in(fire_in),
        .door_open_btn(door_open),
        .travel_ticks(travel_ticks), .door_hold_ticks(door_hold_ticks),
        .events_clear(events_clear),
        .c0_floor(c0_floor), .c1_floor(c1_floor), .c0_dir(c0_dir), .c1_dir(c1_dir),
        .c0_door_state(c0_door), .c1_door_state(c1_door),
        .c0_moving(c0_moving), .c1_moving(c1_moving),
        .c0_pending(c0_pend), .c1_pending(c1_pend),
        .c0_count(c0_cnt), .c1_count(c1_cnt),
        .hall_pending(hall_pending), .hall_cleared(hall_cleared),
        .out_of_service(oos), .dropped(dropped), .dropped_sticky(dropped_sticky), .fire(fire_out)
    );

    // status packing: [2:0] floor, [4:3] dir, [6:5] door, [7] moving, [8] out of service, [13:9] stop count
    assign status_c0 = {18'd0, c0_cnt, oos[0], c0_moving, c0_door, c0_dir, c0_floor};
    assign status_c1 = {18'd0, c1_cnt, oos[1], c1_moving, c1_door, c1_dir, c1_floor};

    // ---------------- stats ----------------
    stats #(.CLKS_PER_MS(CLKS_PER_MS)) u_stats (
        .clk(clk), .rst(rst), .clear(stats_clear),
        .hall_pending(hall_pending), .hall_cleared(hall_cleared),
        .served(served), .total_wait(total_wait), .max_wait(max_wait)
    );
wire [2:0] led_floor  = sel_car ? c1_floor  : c0_floor;
wire  led_moving = sel_car ? c1_moving : c0_moving;
wire  led_moving = sel_car ? c1_moving : c0_moving;
assign led = {led_moving, led_floor};
endmodule
