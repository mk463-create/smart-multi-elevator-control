`timescale 1ns/1ps
// AXI4-Lite slave register file for the elevator system (register map: shared context, Section 7).
// 32-bit registers, word-aligned. Writes assume full 32-bit words (wstrb is ignored), which is
// what PYNQ's MMIO.write does. One outstanding transaction at a time.
module axi_regs #(
    parameter [31:0] VERSION_VAL = 32'hE1E7_0001
) (
    input  wire        aclk,
    input  wire        aresetn,
    // AXI4-Lite slave
    input  wire [5:0]  s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [5:0]  s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    // ---- to the core (control) ----
    output reg         call_valid,       // one-cycle strobe from CALL_IN[8]
    output reg  [2:0]  call_floor,
    output reg         call_dir,
    output reg         call_type,
    output reg         call_car,
    output wire [1:0]  emergency,
    output wire [1:0]  overload,
    output wire        fire,
    output wire [1:0]  door_open,
    output wire        auto_traffic,
    output reg         soft_reset,       // one-cycle strobe, CTRL[8]
    output reg         stats_clear,      // one-cycle strobe, CTRL[9]
    output reg  [31:0] travel_ticks,
    output reg  [31:0] door_hold_ticks,
    output reg  [31:0] traffic_rate,
    output reg         seed_load,        // one-cycle strobe on LFSR_SEED write
    output reg  [15:0] seed,

    // ---- from the core (status) ----
    input  wire [31:0] status_c0,
    input  wire [31:0] status_c1,
    input  wire [23:0] pend_c0,
    input  wire [23:0] pend_c1,
    input  wire [15:0] lfsr_value,
    input  wire [31:0] served,
    input  wire [31:0] total_wait,
    input  wire [31:0] max_wait,
    input  wire        dropped_sticky,   // EVENTS[0], latched inside Affan's core
    output wire        events_clear      // one-cycle strobe from CTRL[10] (clears the sticky bit)
);
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    // the write is performed on the cycle both ready signals are high
    wire       wr_en  = s_axi_awready && s_axi_awvalid && s_axi_wready && s_axi_wvalid;
    wire [3:0] wr_idx = s_axi_awaddr[5:2];

    // ---------------- write channel ----------------
    always @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_awready <= 1'b0;
            s_axi_wready  <= 1'b0;
            s_axi_bvalid  <= 1'b0;
        end else begin
            if (!s_axi_awready && s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid) begin
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
            end else begin
                s_axi_awready <= 1'b0;
                s_axi_wready  <= 1'b0;
            end
            if (wr_en)
                s_axi_bvalid <= 1'b1;
            else if (s_axi_bvalid && s_axi_bready)
                s_axi_bvalid <= 1'b0;
        end
    end

    reg [7:0]  ctrl_reg;                 // CTRL[7:0] (storable bits)
    assign events_clear = wr_en && (wr_idx == 4'd1) && s_axi_wdata[10];

    assign emergency    = ctrl_reg[1:0];
    assign overload     = ctrl_reg[3:2];
    assign fire         = ctrl_reg[4];
    assign door_open    = ctrl_reg[6:5];
    assign auto_traffic = ctrl_reg[7];

    always @(posedge aclk) begin
        if (!aresetn) begin
            call_valid      <= 1'b0;
            call_floor      <= 3'd0;
            call_dir        <= 1'b0;
            call_type       <= 1'b0;
            call_car        <= 1'b0;
            ctrl_reg        <= 8'd0;
            soft_reset      <= 1'b0;
            stats_clear     <= 1'b0;
            seed_load       <= 1'b0;
            seed            <= 16'hACE1;
            travel_ticks    <= 32'd100_000_000;    // 1 s per floor at 100 MHz
            door_hold_ticks <= 32'd300_000_000;    // 3 s
            traffic_rate    <= 32'd500_000_000;    // 5 s between random calls
        end else begin
            // strobes default to 0 every cycle, so one write = one pulse
            call_valid  <= 1'b0;
            soft_reset  <= 1'b0;
            stats_clear <= 1'b0;
            seed_load   <= 1'b0;
            if (wr_en) begin
                case (wr_idx)
                    4'd0: begin                         // 0x00 CALL_IN
                        call_floor <= s_axi_wdata[2:0];
                        call_dir   <= s_axi_wdata[3];
                        call_type  <= s_axi_wdata[4];
                        call_car   <= s_axi_wdata[5];
                        call_valid <= s_axi_wdata[8];
                    end
                    4'd1: begin                         // 0x04 CTRL
                        ctrl_reg    <= s_axi_wdata[7:0];
                        soft_reset  <= s_axi_wdata[8];
                        stats_clear <= s_axi_wdata[9];
                    end
                    4'd6:  travel_ticks    <= s_axi_wdata;   // 0x18
                    4'd7:  door_hold_ticks <= s_axi_wdata;   // 0x1C
                    4'd8:  traffic_rate    <= s_axi_wdata;   // 0x20
                    4'd9:  begin                              // 0x24 LFSR_SEED
                        seed      <= s_axi_wdata[15:0];
                        seed_load <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end

    // ---------------- read channel ----------------
    reg [3:0] rd_idx;
    always @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_arready <= 1'b0;
            s_axi_rvalid  <= 1'b0;
            s_axi_rdata   <= 32'd0;
            rd_idx        <= 4'd0;
        end else begin
            if (!s_axi_arready && s_axi_arvalid && !s_axi_rvalid) begin
                s_axi_arready <= 1'b1;
                rd_idx        <= s_axi_araddr[5:2];
            end else begin
                s_axi_arready <= 1'b0;
            end
            if (s_axi_arready && s_axi_arvalid && !s_axi_rvalid) begin
                s_axi_rvalid <= 1'b1;
                case (rd_idx)
                    4'd1:  s_axi_rdata <= {22'd0, 2'b00, ctrl_reg};   // CTRL read-back (strobes read 0)
                    4'd2:  s_axi_rdata <= status_c0;
                    4'd3:  s_axi_rdata <= status_c1;
                    4'd4:  s_axi_rdata <= {8'd0, pend_c0};
                    4'd5:  s_axi_rdata <= {8'd0, pend_c1};
                    4'd6:  s_axi_rdata <= travel_ticks;
                    4'd7:  s_axi_rdata <= door_hold_ticks;
                    4'd8:  s_axi_rdata <= traffic_rate;
                    4'd10: s_axi_rdata <= {16'd0, lfsr_value};
                    4'd11: s_axi_rdata <= served;
                    4'd12: s_axi_rdata <= total_wait;
                    4'd13: s_axi_rdata <= max_wait;
                    4'd14: s_axi_rdata <= VERSION_VAL;
                    4'd15: s_axi_rdata <= {31'd0, dropped_sticky};
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end
endmodule
