`timescale 1ns/1ps
// Pseudo-random hallway-call generator (v1: hallway calls only).
// A rate timer fires every `rate` clock ticks while `enable` is high. On each hit the floor
// is lfsr[2:0] and the direction lfsr[3]; impossible calls (down at floor 0, up at floor 7)
// have their direction flipped. Output is a one-cycle call_valid pulse with stable floor/dir.
module traffic_gen (
    input  wire        clk,
    input  wire        rst,
    input  wire        enable,       // auto-traffic switch
    input  wire [31:0] rate,         // ticks between calls; 0 = no calls
    input  wire        seed_load,
    input  wire [15:0] seed,
    output reg         call_valid,   // one-cycle pulse
    output reg  [2:0]  call_floor,
    output reg         call_dir,     // 1 = up, 0 = down
    output wire [15:0] lfsr_value
);
    wire [15:0] q;
    assign lfsr_value = q;

    lfsr16 u_lfsr (
        .clk(clk), .rst(rst), .seed_load(seed_load), .seed(seed), .q(q)
    );

    reg [31:0] cnt;
    // cnt + 1 >= rate keeps working even if `rate` is lowered below the current count.
    wire hit = enable && (rate != 32'd0) && ((cnt + 32'd1) >= rate);

    wire [2:0] f_raw = q[2:0];
    wire       d_raw = q[3];
    wire       d_fix = (f_raw == 3'd0) ? 1'b1 :     // no DOWN call at the ground floor
                       (f_raw == 3'd7) ? 1'b0 :     // no UP call at the top floor
                       d_raw;

    always @(posedge clk) begin
        if (rst) begin
            cnt        <= 32'd0;
            call_valid <= 1'b0;
            call_floor <= 3'd0;
            call_dir   <= 1'b1;
        end else begin
            call_valid <= hit;
            if (!enable || hit)
                cnt <= 32'd0;
            else
                cnt <= cnt + 32'd1;
            if (hit) begin
                call_floor <= f_raw;
                call_dir   <= d_fix;
            end
        end
    end
endmodule
