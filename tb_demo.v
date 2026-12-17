`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_demo - presentation version of Mridhula's tb_system.
//
// Same stimulus, same order, same checks as tb_system (so it passes where
// tb_system passes), plus:
//   * phase banners in the Tcl console and a text label in the waveform
//   * waveform-friendly probes (floors, text door/direction, pending vectors)
//   * a console log of every floor change and door change
//   * STEP_THROUGH = 1 pauses at the start of each phase ($stop); type
//     `run all` in the Tcl console to continue.  Set it to 0 for a straight run.
// Add this file to the SIMULATION set only and set tb_demo as the sim top.
// -----------------------------------------------------------------------------
module tb_demo;
    parameter STEP_THROUGH = 1;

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

    // short door open/close time so the sim stays readable (same as tb_system)
    defparam dut.u_core.u_car0.DOOR_MOVE_TICKS = 4;
    defparam dut.u_core.u_car1.DOOR_MOVE_TICKS = 4;

    // ---------------- waveform probes (read-only, no effect on the design) ----------------
    wire [2:0]  c0_floor   = dut.u_core.u_car0.cur_floor;
    wire [2:0]  c1_floor   = dut.u_core.u_car1.cur_floor;
    wire [1:0]  c0_dir     = dut.u_core.u_car0.direction;
    wire [1:0]  c1_dir     = dut.u_core.u_car1.direction;
    wire [1:0]  c0_door    = dut.u_core.u_car0.door_state;
    wire [1:0]  c1_door    = dut.u_core.u_car1.door_state;
    wire        c0_moving  = dut.u_core.u_car0.moving;
    wire        c1_moving  = dut.u_core.u_car1.moving;
    wire [23:0] c0_pending = dut.u_core.u_car0.req_pending;   // {in_car, hall_dn, hall_up}
    wire [23:0] c1_pending = dut.u_core.u_car1.req_pending;

    reg [8*7-1:0] c0_door_txt, c1_door_txt;
    reg [8*4-1:0] c0_dir_txt,  c1_dir_txt;
    reg [8*28-1:0] phase_txt = "RESET";

    function [8*7-1:0] door_name(input [1:0] d);
        case (d)
            2'b00: door_name = "CLOSED";
            2'b01: door_name = "OPENING";
            2'b10: door_name = "OPEN";
            default: door_name = "CLOSING";
        endcase
    endfunction
    function [8*4-1:0] dir_name(input [1:0] d);
        case (d)
            2'b00: dir_name = "IDLE";
            2'b01: dir_name = "UP";
            2'b10: dir_name = "DOWN";
            default: dir_name = "??";
        endcase
    endfunction
    always @* begin
        c0_door_txt = door_name(c0_door);  c1_door_txt = door_name(c1_door);
        c0_dir_txt  = dir_name(c0_dir);    c1_dir_txt  = dir_name(c1_dir);
    end

    // ---------------- console log of what the cars do ----------------
    always @(c0_floor) if (aresetn) $display("[%0d ns] CAR0 now at floor %0d", $time, c0_floor);
    always @(c1_floor) if (aresetn) $display("[%0d ns] CAR1 now at floor %0d", $time, c1_floor);
    always @(c0_door)  if (aresetn) $display("[%0d ns] CAR0 door %0s", $time, door_name(c0_door));
    always @(c1_door)  if (aresetn) $display("[%0d ns] CAR1 door %0s", $time, door_name(c1_door));

    // ---------------- AXI master tasks (unchanged from tb_system) ----------------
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

    localparam A_CALL = 6'h00, A_CTRL = 6'h04, A_ST0 = 6'h08, A_ST1 = 6'h0C, A_P0 = 6'h10, A_P1 = 6'h14,
               A_TRAVEL = 6'h18, A_HOLD = 6'h1C, A_RATE = 6'h20, A_SEED = 6'h24, A_LFSR = 6'h28,
               A_SERVED = 6'h2C, A_TOTAL = 6'h30, A_MAX = 6'h34, A_VER = 6'h38, A_EVT = 6'h3C;

    integer errors = 0;
    task check(input ok, input [8*56-1:0] msg);
        begin
            if (!ok) begin errors = errors + 1; $display("   FAIL: %0s", msg); end
            else $display("   PASS: %0s", msg);
        end
    endtask

    // banner + waveform label + optional pause
    task phase(input [8*28-1:0] name, input [8*96-1:0] note);
        begin
            phase_txt = name;
            $display("");
            $display("==============================================================");
            $display(" PHASE: %0s", name);
            $display(" %0s", note);
            $display("==============================================================");
            if (STEP_THROUGH) begin
                $display(">>> paused: explain the phase, then type  run all  to continue");
                $stop;
            end
        end
    endtask

    function [31:0] hall_call(input [2:0] floor, input up);
        hall_call = (32'd1 << 8) | (up ? 32'd8 : 32'd0) | floor;
    endfunction
    function [31:0] car_call(input car, input [2:0] floor);
        car_call = (32'd1 << 8) | (32'd1 << 4) | (car ? 32'd32 : 32'd0) | floor;
    endfunction

    reg [31:0] r, r2, s0, s1, p0, p1;
    reg ok;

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
        #200_000_000;
        $display("FAIL: watchdog timeout");
        $finish;
    end

    initial begin
        repeat (5) @(posedge clk);
        #1 aresetn = 1;
        repeat (3) @(posedge clk);

        // ------------------------------------------------------------------
        phase("1 SETUP", "Read VERSION, program timing and the LFSR seed over AXI");
        axi_read(A_VER, r);
        check(r == 32'hE1E7_0001, "VERSION register reads 0xE1E70001");
        axi_write(A_TRAVEL, 32'd20);
        axi_write(A_HOLD,   32'd40);
        axi_read(A_TRAVEL, r);
        check(r == 32'd20, "TRAVEL_TICKS write/read back");
        axi_write(A_SEED, 32'h1234);
        axi_read(A_LFSR, r); axi_read(A_LFSR, r2);
        check(r != 0 && r2 != 0 && r != r2, "LFSR_VALUE readable, non-zero and advancing");

        // ------------------------------------------------------------------
        phase("2 DISPATCH ONE CALL", "Hall call floor 3 UP, both cars idle at 0: tie goes to car 0");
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

        // ------------------------------------------------------------------
        phase("3 TWO CALLS IN A ROW", "Hall calls floor 6 DOWN and floor 2 UP are queued back to back");
        axi_write(A_CALL, hall_call(3'd6, 1'b0));
        axi_write(A_CALL, hall_call(3'd2, 1'b1));
        wait_quiet(4000);
        axi_read(A_SERVED, r);
        check(r == 3, "both calls served, SERVED = 3");
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p0 == 0 && p1 == 0, "no requests left pending");

        // ------------------------------------------------------------------
        phase("4 IN-CAR CALL", "Passenger inside car 1 presses floor 5 (goes straight to car 1)");
        axi_write(A_CALL, car_call(1'b1, 3'd5));
        wait_car(1, 3'd5, 2'b10, 3000, ok);
        check(ok, "car 1 reaches floor 5 for in-car call");
        wait_quiet(2000);
        axi_read(A_SERVED, r);
        check(r == 3, "in-car call does not count as a served hallway call");

        // ------------------------------------------------------------------
        phase("5 DUPLICATE CALL", "Same hall call pressed twice: stored once, in one car only");
        axi_write(A_CALL, hall_call(3'd4, 1'b1));
        axi_write(A_CALL, hall_call(3'd4, 1'b1));
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(((p0[3:0] | p1[3:0]) == 0) && (p0[4] ^ p1[4]) && ((p0 & p1) == 0),
              "duplicate call kept once, in one car only");
        wait_quiet(3000);
        axi_read(A_SERVED, r);
        check(r == 4, "duplicate counted once, SERVED = 4");

        // ------------------------------------------------------------------
        phase("6 OVERLOAD CAR 0", "Car 0 overloaded: door held open, new call goes to car 1");
        axi_write(A_CTRL, 32'h04);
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

        // ------------------------------------------------------------------
        phase("7 BOTH CARS DOWN", "Emergency on both cars: the call is rejected and EVENTS[0] latches");
        axi_write(A_CTRL, 32'h03);
        axi_write(A_CALL, hall_call(3'd2, 1'b0));
        axi_read(A_P0, p0); axi_read(A_P1, p1);
        check(p0[15:0] == 0 && p1[15:0] == 0, "dropped call is not stored");
        axi_read(A_EVT, r);
        check(r[0] == 1'b1, "EVENTS[0] (dropped) is set");
        axi_write(A_CTRL, 32'h403);
        axi_read(A_EVT, r);
        check(r[0] == 1'b0, "EVENTS[0] cleared by CTRL[10]");
        axi_write(A_CTRL, 32'h00);

        // ------------------------------------------------------------------
        phase("8 FIRE RECALL", "Both cars sent away from floor 0, then fire: recall, doors open, calls wiped");
        axi_write(A_CALL, car_call(1'b0, 3'd7));
        axi_write(A_CALL, car_call(1'b1, 3'd6));
        repeat (60) @(posedge clk);
        axi_read(A_ST0, s0); axi_read(A_ST1, s1);
        check(s0[2:0] != 0 || s1[2:0] != 0 || s0[7] || s1[7], "cars are away from floor 0 before fire");
        axi_write(A_CTRL, 32'h10);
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

        // ------------------------------------------------------------------
        phase("9 AUTO TRAFFIC + STATS", "LFSR generates random hall calls; stats count calls and waits");
        axi_write(A_CTRL, 32'h100);
        repeat (5) @(posedge clk);
        axi_read(A_SERVED, r);
        check(r == 0, "soft reset clears SERVED");
        axi_write(A_RATE, 32'd300);
        axi_write(A_CTRL, 32'h80);
        repeat (40000) @(posedge clk);
        axi_write(A_CTRL, 32'h00);
        wait_quiet(8000);
        axi_read(A_SERVED, r);
        check(r >= 8, "auto-traffic: many calls served");
        axi_read(A_TOTAL, r);  axi_read(A_MAX, r2);
        check(r > 0 && r2 > 0 && r >= r2, "TOTAL_WAIT and MAX_WAIT consistent");
        axi_read(A_SERVED, s0);
        $display("   STATS: served=%0d  total_wait=%0d ms  max_wait=%0d ms  avg=%0d ms",
                 s0, r, r2, (s0 != 0) ? (r / s0) : 0);
        axi_write(A_CTRL, 32'h200);
        repeat (3) @(posedge clk);
        axi_read(A_SERVED, r);
        check(r == 0, "stats clear via CTRL[9]");

        phase_txt = "DONE";
        $display("");
        if (errors == 0) $display("TB_DEMO: ALL PASSED");
        else             $display("TB_DEMO: %0d FAILED", errors);
        if (STEP_THROUGH) $stop; else $finish;
    end
endmodule
