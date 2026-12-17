`timescale 1ns/1ps
// Self-checking testbench: LFSR period, zero-seed rejection, seed load, call spacing,
// no impossible calls, enable gating, rate = 0.
module tb_traffic_gen;
    reg clk = 0;
    always #5 clk = ~clk;

    reg         rst = 1, enable = 0, seed_load = 0;
    reg  [31:0] rate = 32'd50;
    reg  [15:0] seed = 16'd0;
    wire        call_valid, call_dir;
    wire [2:0]  call_floor;
    wire [15:0] lv;

    traffic_gen dut (.clk(clk), .rst(rst), .enable(enable), .rate(rate),
                     .seed_load(seed_load), .seed(seed),
                     .call_valid(call_valid), .call_floor(call_floor),
                     .call_dir(call_dir), .lfsr_value(lv));

    integer errors = 0;
    task check(input ok, input [8*48-1:0] msg);
        begin
            if (!ok) begin errors = errors + 1; $display("FAIL: %0s", msg); end
            else $display("PASS: %0s", msg);
        end
    endtask

    integer n, calls, last, cyc, bad_dir, bad_gap, double_pulse;
    reg [15:0] start;
    reg prev_valid;

    // call monitor
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (call_valid) begin
            calls <= calls + 1;
            if ((call_floor == 3'd0 && call_dir == 1'b0) || (call_floor == 3'd7 && call_dir == 1'b1))
                bad_dir <= bad_dir + 1;
            if (last >= 0 && (cyc - last) != rate) bad_gap <= bad_gap + 1;
            last <= cyc;
            if (prev_valid) double_pulse <= double_pulse + 1;
        end
        prev_valid <= call_valid;
    end

    initial begin
        cyc = 0; calls = 0; last = -1; bad_dir = 0; bad_gap = 0; double_pulse = 0; prev_valid = 0;
        repeat (4) @(posedge clk);
        #1 rst = 0;

        // 1) LFSR period must be 65535 (maximal length) and never hit zero
        @(posedge clk); #1 start = lv;
        n = 0;
        begin : per
            forever begin
                @(posedge clk); #1 n = n + 1;
                if (lv == 16'd0) begin errors = errors + 1; $display("FAIL: LFSR reached zero"); end
                if (lv == start || n > 70000) disable per;
            end
        end
        check(n == 65535, "LFSR period is 65535");

        // 2) a zero seed is ignored
        #1 seed = 16'd0; seed_load = 1;
        @(posedge clk); #1 seed_load = 0;
        repeat (1000) begin @(posedge clk); #1 if (lv == 16'd0) errors = errors + 1; end
        check(lv != 16'd0, "zero seed rejected");

        // 3) a non-zero seed loads
        #1 seed = 16'h1234; seed_load = 1;
        @(posedge clk); #1 seed_load = 0;
        check(lv == 16'h1234, "seed 0x1234 loaded");

        // 4) calls every `rate` ticks, never impossible, single-cycle pulses
        calls = 0; last = -1; bad_dir = 0; bad_gap = 0; double_pulse = 0;
        enable = 1; rate = 50;
        repeat (20000) @(posedge clk);
        check(calls >= 390 && calls <= 400, "about 400 calls in 20000 ticks");
        check(bad_gap == 0, "calls exactly `rate` ticks apart");
        check(bad_dir == 0, "no DOWN at floor 0 / UP at floor 7");
        check(double_pulse == 0, "call_valid is a one-cycle pulse");

        // 5) enable low -> no calls
        enable = 0; @(posedge clk); @(posedge clk); calls = 0;
        repeat (500) @(posedge clk);
        check(calls == 0, "no calls while disabled");

        // 6) rate = 0 -> no calls
        enable = 1; rate = 0; calls = 0;
        repeat (500) @(posedge clk);
        check(calls == 0, "no calls when rate = 0");

        if (errors == 0) $display("TB_TRAFFIC_GEN: ALL PASSED");
        else             $display("TB_TRAFFIC_GEN: %0d FAILED", errors);
        $finish;
    end
endmodule
