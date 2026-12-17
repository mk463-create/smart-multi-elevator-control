`timescale 1ns / 1ps
// Movement unit: 8-floor up/down counter + programmable travel timer.
// go (one-clock pulse from the scheduler) starts a trip of ONE floor in direction go_up.
// After travel_ticks clocks the floor counter moves by 1 and moving drops.
// freeze holds the travel timer (emergency stop): the car stays between floors.
// The counter saturates at 0 and 7.
module movement_unit (
    input             clk,
    input             rst,              // synchronous, active-high
    input             go,
    input             go_up,
    input             freeze,
    input      [31:0] travel_ticks,     // clocks per floor (0 behaves as 1)
    output reg [2:0]  floor  = 3'd0,
    output reg        moving = 1'b0     // high while between floors
);
    reg [31:0] cnt    = 32'd0;
    reg        dir_up = 1'b0;           // direction latched at the start of the step

    always @(posedge clk) begin
        if (rst) begin
            floor  <= 3'd0;
            moving <= 1'b0;
            cnt    <= 32'd0;
            dir_up <= 1'b0;
        end else if (!moving) begin
            if (go) begin
                moving <= 1'b1;
                dir_up <= go_up;
                cnt    <= 32'd0;
            end
        end else if (!freeze) begin
            if (cnt + 32'd1 >= travel_ticks) begin       // step finished
                moving <= 1'b0;
                cnt    <= 32'd0;
                if (dir_up) begin
                    if (floor != 3'd7) floor <= floor + 3'd1;   // up counter
                end else begin
                    if (floor != 3'd0) floor <= floor - 3'd1;   // down counter
                end
            end else
                cnt <= cnt + 32'd1;
        end
    end
endmodule
