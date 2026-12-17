`timescale 1ns / 1ps
// Self-checking testbench for ONE elevator car (ports per shared context, Section 6).
// Includes a small req_memory model: set wins over clear, cleared by req_clear,
// and wiped while fire is high (like the safety layer's clear_all) unless wipe_en = 0.
module tb_elevator_car;
    reg         clk = 0, rst = 1;
    reg         door_open_btn = 0, emergency = 0, overload = 0, fire = 0;
    reg  [23:0] press = 0;                         // one-clock call pulses (24-bit layout)
    reg  [31:0] travel = 32'd3, hold = 32'd6;      // 3 clocks per floor, door open 6 clocks
    reg  [23:0] req = 0;                           // request-memory model
    reg         wipe_en = 1, wipe_pulse = 0;

    wire [23:0] req_clear;
    wire [2:0]  cur_floor;
    wire [1:0]  direction, door_state;
    wire        moving;
    wire        idle = (direction == 2'b00) && (door_state == 2'b00) && !moving;
    wire        wipe = (wipe_en & fire) | wipe_pulse;

    integer errors = 0, n = 0, t;
    reg [2:0]  log [0:63];                         // floor of every stop, in order
    reg [23:0] seen = 0;                           // every req_clear bit seen since last reset of `seen`
    reg [2:0]  f0, maxf = 0, fprev = 0;
    reg [1:0]  ds_prev = 0;
    reg [23:0] clr_prev = 0;

    // call-mask helpers (layout: { in_car[7:0], hall_dn[7:0], hall_up[7:0] })
    function [23:0] UP;  input [2:0] f; begin UP  = 24'd1 << f;        end endfunction
    function [23:0] DN;  input [2:0] f; begin DN  = 24'd1 << (8 + f);  end endfunction
    function [23:0] CAR; input [2:0] f; begin CAR = 24'd1 << (16 + f); end endfunction

    elevator_car #(.DOOR_MOVE_TICKS(2)) dut (
        .clk(clk), .rst(rst), .req_pending(req),
        .travel_ticks(travel), .door_hold_ticks(hold),
        .door_open_btn(door_open_btn), .emergency(emergency),
        .overload(overload), .fire(fire),
        .req_clear(req_clear), .cur_floor(cur_floor),
        .direction(direction), .door_state(door_state), .moving(moving)
    );

    always #5 clk = ~clk;                          // 100 MHz

    // ---- req_memory model: set wins over clear; wiped by reset / clear_all ----
    always @(posedge clk)
        if (rst | wipe) req <= 0;
        else            req <= (req & ~req_clear) | press;

    // ---- log every stop: door goes CLOSED -> OPENING ----
    always @(posedge clk) begin
        ds_prev <= door_state;
        if (!rst && ds_prev == 2'b00 && door_state == 2'b01) begin
            log[n] = cur_floor; n = n + 1;
        end
        seen     <= seen | req_clear;
        clr_prev <= req_clear;
        if (cur_floor > maxf) maxf = cur_floor;
    end

    // ---- always-on checkers ----
    always @(posedge clk) if (!rst) begin
        if (moving && door_state !== 2'b00) begin
            $display("FAIL %0t: INTERLOCK broken - moving with door not closed", $time);
            errors = errors + 1;
        end
        if (cur_floor !== fprev && !((cur_floor - fprev) === 3'd1 || (fprev - cur_floor) === 3'd1)) begin
            $display("FAIL %0t: floor jumped %0d -> %0d", $time, fprev, cur_floor);
            errors = errors + 1;
        end
        if ((req_clear & clr_prev) !== 24'd0) begin
            $display("FAIL %0t: req_clear is not a one-clock pulse", $time);
            errors = errors + 1;
        end
        fprev <= cur_floor;
    end

    // ---- helper tasks ----
    task check(input cond, input [8*60:1] msg);
        if (!cond) begin $display("FAIL %0t: %0s", $time, msg); errors = errors + 1; end
    endtask

    task do_press(input [23:0] mask);              // press for exactly one clock
        begin @(negedge clk) press = mask; @(negedge clk) press = 0; end
    endtask

    task wait_idle;                                // everything served, car resting
        begin
            t = 0; @(negedge clk);
            while (!(idle && req == 0) && t < 3000) begin @(negedge clk); t = t + 1; end
            check(t < 3000, "timeout waiting for idle");
        end
    endtask

    task wait_floor(input [2:0] f);
        begin
            t = 0;
            while (cur_floor !== f && t < 3000) begin @(negedge clk); t = t + 1; end
            check(t < 3000, "timeout waiting for floor");
        end
    endtask

    task wait_door(input [1:0] s);
        begin
            t = 0;
            while (door_state !== s && t < 3000) begin @(negedge clk); t = t + 1; end
            check(t < 3000, "timeout waiting for door state");
        end
    endtask

    task wait_fire_done;                           // floor 0 with the door open
        begin
            t = 0;
            while (!(cur_floor === 3'd0 && door_state === 2'b10) && t < 3000) begin @(negedge clk); t = t + 1; end
            check(t < 3000, "timeout waiting for fire recall to floor 0");
        end
    endtask

    // ---- stimulus ----
    initial begin
        // T1: reset state
        repeat (3) @(negedge clk);
        rst = 0; @(negedge clk);
        check(cur_floor == 0 && direction == 0 && door_state == 0 && !moving && idle, "T1 reset: floor 0, idle, door closed");

        // T2: in-car request, floor 3
        n = 0; seen = 0; do_press(CAR(3)); wait_idle;
        check(n == 1 && log[0] == 3 && cur_floor == 3, "T2 in-car request to floor 3");
        check(seen == CAR(3), "T2 req_clear uses the in-car bit [19]");

        // T3: hall UP call on the floor the car is already on
        n = 0; seen = 0; f0 = cur_floor; do_press(UP(3)); wait_idle;
        check(n == 1 && log[0] == 3 && cur_floor == f0, "T3 own-floor call: door only, no motion");
        check(seen == UP(3), "T3 req_clear uses the hall-up bit [3]");

        // T4a: two requests together, one above, one below (tie -> up first, then reverse)
        n = 0; do_press(CAR(6) | CAR(1)); wait_idle;
        check(n == 2 && log[0] == 6 && log[1] == 1, "T4a tie: 6 then 1");
        // T4b: two requests together, same direction -> ascending order
        n = 0; do_press(CAR(4) | CAR(2)); wait_idle;
        check(n == 2 && log[0] == 2 && log[1] == 4, "T4b same direction: 2 then 4");

        // T5: reversal in the middle of a trip (car at 4 heads for 7)
        n = 0; do_press(CAR(7));
        wait_floor(3'd5);
        do_press(CAR(6));                          // on the way -> must stop
        do_press(CAR(2));                          // behind -> only after 7
        wait_idle;
        check(n == 3 && log[0] == 6 && log[1] == 7 && log[2] == 2, "T5 SCAN order 6,7 then reverse to 2");

        // T5b: hall-call direction rules (car at 2 heads for 6)
        n = 0; seen = 0; do_press(CAR(6));
        wait_floor(3'd3);
        do_press(DN(4) | UP(5));                   // DN(4) is against the sweep, UP(5) is with it
        wait_idle;
        check(n == 3 && log[0] == 5 && log[1] == 6 && log[2] == 4, "T5b order 5 (up call), 6, then 4 (down call)");
        check(seen == (UP(5) | CAR(6) | DN(4)), "T5b every request cleared exactly once");

        // T5c: down call at the top is served at the far end of an upward sweep
        n = 0; seen = 0; do_press(DN(7)); wait_idle;
        check(n == 1 && log[0] == 7 && cur_floor == 7 && seen == DN(7), "T5c hall-down call at floor 7 served");
        // T5d: up call at the bottom is served at the far end of a downward sweep
        n = 0; seen = 0; do_press(UP(0)); wait_idle;
        check(n == 1 && log[0] == 0 && cur_floor == 0 && seen == UP(0), "T5d hall-up call at floor 0 served");

        // T6: call for this floor while the door is CLOSING -> door must reopen
        n = 0; do_press(CAR(5)); wait_floor(3'd5);
        wait_door(2'd3);
        press = CAR(5); @(negedge clk) press = 0;
        @(negedge clk);
        check(door_state == 2'd1, "T6 closing door reopens (OPENING)");
        wait_idle;
        check(cur_floor == 5, "T6 car stayed on floor 5");

        // T7: door-open button resets the hold timer
        do_press(CAR(5));
        wait_door(2'd2);
        repeat (3) @(negedge clk);
        door_open_btn = 1; @(negedge clk) door_open_btn = 0;
        repeat (4) @(negedge clk);                 // the original timer would have expired by now
        check(door_state == 2'd2, "T7 hold timer restarted by door-open button");
        wait_idle;

        // T8: overload keeps the door open and the car does not move
        overload = 1; do_press(CAR(2));
        repeat (30) @(negedge clk);
        check(cur_floor == 5 && door_state == 2'd2 && !moving, "T8 overload: door open, car stays");
        overload = 0; wait_idle;
        check(cur_floor == 2, "T8 car leaves for floor 2 after overload ends");

        // T9: emergency freezes the car mid-trip
        do_press(CAR(7));
        while (!moving) @(negedge clk);
        emergency = 1; f0 = cur_floor; repeat (20) @(negedge clk);
        check(cur_floor == f0 && moving, "T9 emergency: car frozen mid-trip");
        emergency = 0; wait_idle;
        check(cur_floor == 7, "T9 car resumes and reaches 7");

        // T10: full travel to the ground floor, no overshoot
        do_press(CAR(0)); wait_idle;
        check(cur_floor == 0, "T10 reaches floor 0");

        // F1: fire mid-travel (memory NOT wiped, so the car itself must ignore req_pending)
        n = 0; seen = 0; wipe_en = 0;
        do_press(CAR(7));
        wait_floor(3'd3);
        while (!moving) @(negedge clk);            // car is between 3 and 4
        fire = 1; maxf = cur_floor;
        do_press(CAR(2));                          // pending request that must be ignored
        wait_fire_done;
        check(maxf == 3'd4, "F1 finished the step to 4, then reversed (never above 4)");
        check(n == 1 && log[0] == 0, "F1 no stop on the way down, only floor 0");
        check(req != 0 && seen == 0, "F1 pending requests ignored, none cleared");
        repeat (30) @(negedge clk);
        check(cur_floor == 0 && door_state == 2'd2, "F1 door stays open while fire");
        wipe_pulse = 1; fire = 0; @(negedge clk) wipe_pulse = 0;   // safety clears memory, fire ends
        wait_idle;
        check(cur_floor == 0, "F1 back to normal at floor 0");
        wipe_en = 1;

        // F2: fire while the door is open -> it must close first, then leave
        n = 0; do_press(CAR(3)); wait_floor(3'd3);
        wait_door(2'd2);
        fire = 1;
        wait_door(2'd3);
        wait_fire_done;
        check(n == 2 && log[0] == 3 && log[1] == 0, "F2 stops: floor 3 then floor 0");
        repeat (20) @(negedge clk);
        check(cur_floor == 0 && door_state == 2'd2, "F2 door open at floor 0 during fire");
        fire = 0; wait_idle;
        check(cur_floor == 0, "F2 back to normal at floor 0");

        // F3: emergency, then fire (fire overrides emergency)
        do_press(CAR(6));
        while (!moving) @(negedge clk);
        emergency = 1; f0 = cur_floor; repeat (15) @(negedge clk);
        check(cur_floor == f0 && moving, "F3 emergency froze the car");
        fire = 1;                                  // emergency is still high
        wait_fire_done;
        check(cur_floor == 0 && door_state == 2'd2, "F3 fire overrides emergency");
        repeat (10) @(negedge clk);
        emergency = 0; fire = 0; wait_idle;
        check(cur_floor == 0, "F3 back to normal at floor 0");

        if (errors == 0) $display("*** ALL CHECKS PASSED ***");
        else             $display("*** %0d CHECKS FAILED ***", errors);
        $finish;
    end
endmodule
