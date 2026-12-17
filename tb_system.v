`timescale 1ns/1ps
// System-level self-checking testbench. Drives the AXI4-Lite register file exactly the way
// Jupyter (PYNQ MMIO) will, with the stub car / memory / dispatcher / safety modules.
// Short timing values: travel 20 ticks/floor, door hold 40 ticks, stats prescaler 20 clocks/ms.
module tb_system;
    reg clk = 0;
    always #5 clk = ~clk;
    reg aresetn = 0;

    reg  [5:0]  awaddr = 0;  reg awvalid = 0;  reg [31:0] wdata = 0;  reg wvalid = 0;
    reg  [5:0]  araddr = 0;  reg arvalid = 0;
    wire        awready, wready, bvalid, arready, rvalid;
    wire [1:0]  bresp, rresp;
    wire [31:0] rdata;

    elevator_top #(.CLKS_PER_MS(20)) dut (
        .s_axi_aclk(clk), .s_axi_aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(3'b000), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(araddr), .s_axi_arprot(3'b000), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1)
    );

    // When Nadine's REAL elevator_car is in the project, her door open/close time defaults to
    // 50,000,000 ticks, which would make this test run forever. Uncomment these two lines then:
     defparam dut.u_core.u_car0.DOOR_MOVE_TICKS = 4;
     defparam dut.u_core.u_car1.DOOR_MOVE_TICKS = 4;

    // ---------------- AXI master tasks ----------------
    task axi_write(input [5:0] addr, input [31:0] data);
        begin
            @(posedge clk); #1; awaddr = addr; wdata = data; awvalid = 1; wvalid = 1;
            @(posedge clk);
            while (!(awready && wready)) @(posedge clk);
            #1; awvalid = 0; wvalid = 0;
            while (!bvalid) #1;
        end
    endtask

    task axi_read(input [5:0] addr, output [31:0] data);
        begin
            @(posedge clk); #1; araddr = addr; arvalid = 1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            #1; arvalid = 0;
            while (!rvalid) #1;
            data = rdata;
        end
    endtask

    // register addresses
    localparam A_CALL = 6'h00, A_CTRL = 6'h04, A_ST0 = 6'h08, A_ST1 = 6'h0C, A_P0 = 6'h10, A_P1 = 6'h14,
               A_TRAVEL = 6'h18, A_HOLD = 6'h1C, A_RATE = 6'h20, A_SEED = 6'h24, A_LFSR = 6'h28,
               A_SERVED = 6'h2C, A_TOTAL = 6'h30, A_MAX = 6'h34, A_VER = 6'h38, A_EVT = 6'h3C;

    integer errors = 0;
    task check(input ok, input [8*56-1:0] msg);
        begin
            if (!ok) begin errors = errors + 1; $display("FAIL: %0s", msg); end
            else $display("PASS: %0s", msg);
        end
    endtask

    // CALL_IN encoding helpers
    function [31:0] hall_call(input [2:0] floor, input up);
        hall_call = (32'd1 << 8) | (up ? 32'd8 : 32'd0) | floor;
    endfunction
    function [31:0] car_call(input car, input [2:0] floor);
        car_call = (32'd1 << 8) | (32'd1 << 4) | (car ? 32'd32 : 32'd0) | floor;
    endfunction

    reg [31:0] r, r2, s0, s1, p0, p1;
    reg ok;
    integer n, served_before;

    // wait until a car shows the given floor and door state (polls the STATUS register)
    task wait_car(input car, input [2:0] fl, input [1:0] ds, input integer maxpolls, output okk);
        integer k; reg [31:0] s;
        begin
            okk = 0; k = 0;
            while (!okk && k < maxpolls) begin
                axi_read(car ? A_ST1 : A_ST0, s);
                if (s[2:0] == fl && s[6:5] == ds) okk = 1; else k = k + 1;
            end
        end
    endtask

    // wait until nothing is pending, both doors closed and nothing is moving
    task wait_quiet(input integer maxpolls);
        integer k; reg q; reg [31:0] a, b, c, d;
        begin
            q = 0; k = 0;
            while (!q && k < maxpolls) begin
                axi_read(A_P0, a); axi_read(A_P1, b); axi_read(A_ST0, c); axi_read(A_ST1, d);
                if (a == 0 && b == 0 && c[7:5] == 3'b000 && d[7:5] == 3'b000) q = 1; else k = k + 1;
            end
        end
    endtask

    initial begin : watchdog
        #60_000_000;
        $display("FAIL: watchdog timeout");
        $finish;
    end

    initial begin
        repeat (5) @(posedge clk);
        #1 aresetn = 1;
        repeat (3) @(posedge clk);

        // ---- register file basics ----
        axi_read(A_VER, r);
        check(r == 32'hE1E7_0001, "VERSION register reads 0xE1E70001");
        axi_write(A_TRAVEL, 32'd20);
        axi_write(A_HOLD,   32'd40);
        axi_read(A_TRAVEL, r);
        check(r == 32'd20, "TRAVEL_TICKS write/read back");
        axi_write(A_SEED, 32'h1234);
        axi_read(A_LFSR, r); axi_read(A_LFSR, r2);
        check(r != 0 && r2 != 0 && r != r2, "LFSR_VALUE readable, non-zero and advancing");

        // ---- Test 1: single hall call, floor 3 up ----
        axi_write(A_CALL, hall_call(3'd3, 1'b1));
        repeat (4) @(posedge clk);
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p0[3] == 1'b1 && p1 == 0, "call floor 3 UP pending in car 0 only (tie -> car 0)");
        wait_car(0, 3'd3, 2'b10, 2000, ok);
        check(ok, "car 0 reaches floor 3 with door open");
        wait_quiet(2000);
        axi_read(A_SERVED, r);
        check(r == 1, "SERVED = 1 after first call");
        axi_read(A_TOTAL, r);
        check(r > 0, "TOTAL_WAIT > 0 ms");

        // ---- Test 2: two hall calls back to back ----
        axi_write(A_CALL, hall_call(3'd6, 1'b0));
        axi_write(A_CALL, hall_call(3'd2, 1'b1));
        wait_quiet(4000);
        axi_read(A_SERVED, r);
        check(r == 3, "both calls served, SERVED = 3");
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p0 == 0 && p1 == 0, "no requests left pending");

        // ---- Test 3: in-car call for car 1 ----
        axi_write(A_CALL, car_call(1'b1, 3'd5));
        wait_car(1, 3'd5, 2'b10, 3000, ok);
        check(ok, "car 1 reaches floor 5 for in-car call");
        wait_quiet(2000);
        axi_read(A_SERVED, r);
        check(r == 3, "in-car call does not count as a served hallway call");

        // ---- Test 4: duplicate hall call is ignored ----
        axi_write(A_CALL, hall_call(3'd4, 1'b1));
        axi_write(A_CALL, hall_call(3'd4, 1'b1));
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(((p0[3:0] | p1[3:0]) == 0) && (p0[4] ^ p1[4]) && ((p0 & p1) == 0),
              "duplicate call kept once, in one car only");
        wait_quiet(3000);
        axi_read(A_SERVED, r);
        check(r == 4, "duplicate counted once, SERVED = 4");

        // ---- Test 5: overload on car 0 redirects calls to car 1 ----
        axi_write(A_CTRL, 32'h04);                 // overload car 0
        repeat (4) @(posedge clk);
        axi_read(A_ST0, s0);
        check(s0[8] == 1'b1, "car 0 reports out of service");
        axi_write(A_CALL, hall_call(3'd1, 1'b1));
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p1[1] == 1'b1 && p0[1] == 1'b0, "call routed to car 1 while car 0 overloaded");
        wait_car(0, s0[2:0], 2'b10, 1000, ok);
        repeat (300) @(posedge clk);
        axi_read(A_ST0, s0);
        check(s0[6:5] == 2'b10, "car 0 door stays open under overload");
        axi_write(A_CTRL, 32'h00);
        wait_quiet(4000);

        // ---- Test 6: both cars unavailable -> call dropped, event latched ----
        axi_write(A_CTRL, 32'h03);                 // emergency on both cars
        axi_write(A_CALL, hall_call(3'd2, 1'b0));
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p0[15:0] == 0 && p1[15:0] == 0, "dropped call is not stored");
        axi_read(A_EVT, r);
        check(r[0] == 1'b1, "EVENTS[0] (dropped) is set");
        axi_write(A_CTRL, 32'h403);                // keep emergency, clear events
        axi_read(A_EVT, r);
        check(r[0] == 1'b0, "EVENTS[0] cleared by CTRL[10]");
        axi_write(A_CTRL, 32'h00);

        // ---- Test 7: fire recall while cars are away from floor 0 ----
        axi_write(A_CALL, car_call(1'b0, 3'd7));
        axi_write(A_CALL, car_call(1'b1, 3'd6));
        repeat (60) @(posedge clk);
        axi_read(A_ST0, s0); axi_read(A_ST1, s1);
        check(s0[2:0] != 0 || s1[2:0] != 0 || s0[7] || s1[7], "cars are away from floor 0 before fire");
        axi_write(A_CTRL, 32'h10);                 // fire
        wait_car(0, 3'd0, 2'b10, 4000, ok);
        check(ok, "car 0 returns to floor 0, door open (fire)");
        wait_car(1, 3'd0, 2'b10, 4000, ok);
        check(ok, "car 1 returns to floor 0, door open (fire)");
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p0 == 0 && p1 == 0, "requests cleared by fire");
        axi_write(A_CALL, hall_call(3'd4, 1'b1));
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p0 == 0 && p1 == 0, "new calls ignored during fire");
        repeat (400) @(posedge clk);
        axi_read(A_ST0, s0); axi_read(A_ST1, s1);
        check(s0[6:5] == 2'b10 && s1[6:5] == 2'b10 && s0[2:0] == 0 && s1[2:0] == 0,
              "both doors stay open at floor 0 during fire");
        axi_write(A_CTRL, 32'h00);
        wait_quiet(3000);
        axi_read(A_ST0, s0);
        check(s0[6:5] == 2'b00, "doors close after fire is released");

        // ---- Test 8: auto-traffic and stats ----
        axi_write(A_CTRL, 32'h100);                // soft reset: clears stats and cars
        repeat (5) @(posedge clk);
        axi_read(A_SERVED, r);
        check(r == 0, "soft reset clears SERVED");
        axi_write(A_RATE, 32'd300);
        axi_write(A_CTRL, 32'h80);                 // auto-traffic on
        repeat (40000) @(posedge clk);
        axi_write(A_CTRL, 32'h00);                 // auto-traffic off
        wait_quiet(8000);
        axi_read(A_SERVED, r);
        check(r >= 8, "auto-traffic: many calls served");
        axi_read(A_TOTAL, r);  axi_read(A_MAX, r2);
        check(r > 0 && r2 > 0 && r >= r2, "TOTAL_WAIT and MAX_WAIT consistent");
        axi_write(A_CTRL, 32'h200);                // stats clear
        repeat (3) @(posedge clk);
        axi_read(A_SERVED, r);
        check(r == 0, "stats clear via CTRL[9]");

        if (errors == 0) $display("TB_SYSTEM: ALL PASSED");
        else             $display("TB_SYSTEM: %0d FAILED", errors);
        $finish;
    end
endmodule
