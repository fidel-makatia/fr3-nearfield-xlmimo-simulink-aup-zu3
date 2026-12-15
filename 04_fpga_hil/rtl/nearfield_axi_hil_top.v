`timescale 1ns / 1ps
// ============================================================================
//  nearfield_axi_hil_top.v — AXI4-Lite Hardware-in-the-Loop Wrapper for
//  Simulink HDL Coder `NearField_Focus_DUT` on Live Real Digital AUP-ZU3
// ============================================================================
//  AXI4-Lite Memory Map (Base 0x8000_0000):
//    0x0000 : CTRL_REG      [W] bit[0] = start_pulse, bit[1] = mc_en, bit[2] = soft_rst
//    0x0004 : STATUS_REG    [R] bit[0] = busy, bit[1] = done_latched
//    0x0008 : CMD_PARAM_REG [W/R] {g_quad_s16[15:0], g_lin_s16[15:0]}
//    0x000C : CYCLES_REG    [R] exact PL clock cycles elapsed for 64-col beamfocus
//    0x0010 : SIGNATURE_REG [R] 32'h6615_0004 (15 GHz Near-Field XL-MIMO ID)
//
//    0x0100 .. 0x01FC : IQ_WEIGHT_RAM [R] 64 x 32-bit words: {w_imag_s16[15:0], w_real_s16[15:0]}
//    0x0200 .. 0x02FC : PHASE_ADDR_RAM [R] 64 x 32-bit words: {24'd0, phase_addr_u8[7:0]}
// ============================================================================

module nearfield_axi_hil_top #(
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter integer C_S_AXI_ADDR_WIDTH = 12
)(
    input  wire                                S_AXI_ACLK,
    input  wire                                S_AXI_ARESETN,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]       S_AXI_AWADDR,
    input  wire [2:0]                          S_AXI_AWPROT,
    input  wire                                S_AXI_AWVALID,
    output reg                                 S_AXI_AWREADY,
    input  wire [C_S_AXI_DATA_WIDTH-1:0]       S_AXI_WDATA,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0]   S_AXI_WSTRB,
    input  wire                                S_AXI_WVALID,
    output reg                                 S_AXI_WREADY,
    output reg  [1:0]                          S_AXI_BRESP,
    output reg                                 S_AXI_BVALID,
    input  wire                                S_AXI_BREADY,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]       S_AXI_ARADDR,
    input  wire [2:0]                          S_AXI_ARPROT,
    input  wire                                S_AXI_ARVALID,
    output reg                                 S_AXI_ARREADY,
    output reg  [C_S_AXI_DATA_WIDTH-1:0]       S_AXI_RDATA,
    output reg  [1:0]                          S_AXI_RRESP,
    output reg                                 S_AXI_RVALID,
    input  wire                                S_AXI_RREADY,
    output wire [3:0]                          pl_led
);

    reg [31:0] iq_ram   [0:63];
    reg [7:0]  addr_ram [0:63];

    reg [C_S_AXI_ADDR_WIDTH-1:0] awaddr_lat;
    reg aw_cap, w_cap;
    reg [31:0] wdata_lat;

    reg        start_pulse, soft_rst, mc_en_reg;
    reg [15:0] glin_reg, gquad_reg;

    wire rst_sync = (~S_AXI_ARESETN) | soft_rst;

    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            S_AXI_AWREADY <= 1'b0;
            S_AXI_WREADY  <= 1'b0;
            S_AXI_BVALID  <= 1'b0;
            S_AXI_BRESP   <= 2'b00;
            aw_cap        <= 1'b0;
            w_cap         <= 1'b0;
            awaddr_lat    <= {C_S_AXI_ADDR_WIDTH{1'b0}};
            wdata_lat     <= 32'd0;
            start_pulse   <= 1'b0;
            soft_rst      <= 1'b0;
            mc_en_reg     <= 1'b1;
            glin_reg      <= 16'd0;
            gquad_reg     <= 16'd0;
        end else begin
            start_pulse   <= 1'b0;
            soft_rst      <= 1'b0;
            S_AXI_AWREADY <= 1'b0;
            S_AXI_WREADY  <= 1'b0;

            if (!aw_cap && S_AXI_AWVALID && !S_AXI_BVALID) begin
                S_AXI_AWREADY <= 1'b1;
                awaddr_lat    <= S_AXI_AWADDR;
                aw_cap        <= 1'b1;
            end
            if (!w_cap && S_AXI_WVALID && !S_AXI_BVALID) begin
                S_AXI_WREADY <= 1'b1;
                wdata_lat    <= S_AXI_WDATA;
                w_cap        <= 1'b1;
            end

            if (aw_cap && w_cap && !S_AXI_BVALID) begin
                case (awaddr_lat[11:2])
                    10'h000: begin
                        start_pulse <= wdata_lat[0];
                        mc_en_reg   <= wdata_lat[1];
                        soft_rst    <= wdata_lat[2];
                    end
                    10'h002: begin
                        glin_reg  <= wdata_lat[15:0];
                        gquad_reg <= wdata_lat[31:16];
                    end
                    default: ;
                endcase
                S_AXI_BVALID <= 1'b1;
                S_AXI_BRESP  <= 2'b00;
                aw_cap       <= 1'b0;
                w_cap        <= 1'b0;
            end else if (S_AXI_BVALID && S_AXI_BREADY) begin
                S_AXI_BVALID <= 1'b0;
            end
        end
    end

    localparam ST_IDLE  = 2'd0,
               ST_RUN   = 2'd1,
               ST_FLUSH = 2'd2;

    reg [1:0]  state;
    reg        busy_reg, done_reg, hb_tog;
    reg [6:0]  feed_cnt, out_cnt;
    reg [31:0] cycle_cnt;

    reg        dut_valid_in, dut_rst;
    reg  [5:0] dut_elem_u6;

    wire        dut_ce_out, dut_valid_out;
    wire [7:0]  dut_addr_u8;
    wire signed [15:0] dut_wre_s16, dut_wim_s16;

    NearField_Focus_DUT u_simulink_nf_dut (
        .clk           (S_AXI_ACLK),
        .reset         (dut_rst),
        .clk_enable    (1'b1),
        .valid_in      (dut_valid_in),
        .elem_idx_u6   (dut_elem_u6),
        .g_lin_s16     (glin_reg),
        .g_quad_s16    (gquad_reg),
        .mc_en         (mc_en_reg),
        .ce_out        (dut_ce_out),
        .valid_out     (dut_valid_out),
        .phase_addr_u8 (dut_addr_u8),
        .w_real_s16    (dut_wre_s16),
        .w_imag_s16    (dut_wim_s16)
    );

    always @(posedge S_AXI_ACLK) begin
        if (rst_sync) begin
            state        <= ST_IDLE;
            busy_reg     <= 1'b0;
            done_reg     <= 1'b0;
            hb_tog       <= 1'b0;
            feed_cnt     <= 7'd0;
            out_cnt      <= 7'd0;
            cycle_cnt    <= 32'd0;
            dut_valid_in <= 1'b0;
            dut_elem_u6  <= 6'd0;
            dut_rst      <= 1'b1;
        end else begin
            case (state)
                ST_IDLE: begin
                    dut_valid_in <= 1'b0;
                    dut_rst      <= 1'b1;
                    if (start_pulse) begin
                        busy_reg  <= 1'b1;
                        done_reg  <= 1'b0;
                        feed_cnt  <= 7'd0;
                        out_cnt   <= 7'd0;
                        cycle_cnt <= 32'd0;
                        dut_rst   <= 1'b0;
                        state     <= ST_RUN;
                    end
                end

                ST_RUN: begin
                    cycle_cnt    <= cycle_cnt + 32'd1;
                    dut_valid_in <= 1'b1;
                    dut_elem_u6  <= feed_cnt[5:0];
                    if (feed_cnt == 7'd63) begin
                        state <= ST_FLUSH;
                    end else begin
                        feed_cnt <= feed_cnt + 7'd1;
                    end
                end

                ST_FLUSH: begin
                    cycle_cnt    <= cycle_cnt + 32'd1;
                    dut_valid_in <= 1'b0;
                    if (out_cnt == 7'd64) begin
                        busy_reg <= 1'b0;
                        done_reg <= 1'b1;
                        hb_tog   <= ~hb_tog;
                        state    <= ST_IDLE;
                    end
                end
            endcase

            if (state != ST_IDLE && dut_valid_out && (out_cnt < 7'd64)) begin
                iq_ram[out_cnt[5:0]]   <= {dut_wim_s16, dut_wre_s16};
                addr_ram[out_cnt[5:0]] <= dut_addr_u8;
                out_cnt                <= out_cnt + 7'd1;
            end
        end
    end

    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            S_AXI_ARREADY <= 1'b0;
            S_AXI_RVALID  <= 1'b0;
            S_AXI_RRESP   <= 2'b00;
            S_AXI_RDATA   <= 32'd0;
        end else begin
            S_AXI_ARREADY <= 1'b0;
            if (S_AXI_ARVALID && !S_AXI_RVALID) begin
                S_AXI_ARREADY <= 1'b1;
                S_AXI_RVALID  <= 1'b1;
                S_AXI_RRESP   <= 2'b00;
                if (S_AXI_ARADDR[11:8] == 4'h1) begin
                    S_AXI_RDATA <= iq_ram[S_AXI_ARADDR[7:2]];
                end else if (S_AXI_ARADDR[11:8] == 4'h2) begin
                    S_AXI_RDATA <= {24'd0, addr_ram[S_AXI_ARADDR[7:2]]};
                end else begin
                    case (S_AXI_ARADDR[7:2])
                        6'h00: S_AXI_RDATA <= {29'd0, 1'b0, mc_en_reg, 1'b0};
                        6'h01: S_AXI_RDATA <= {30'd0, done_reg, busy_reg};
                        6'h02: S_AXI_RDATA <= {gquad_reg, glin_reg};
                        6'h03: S_AXI_RDATA <= cycle_cnt;
                        6'h04: S_AXI_RDATA <= 32'h6615_0004;
                        default: S_AXI_RDATA <= 32'hDEAD_C0DE;
                    endcase
                end
            end else if (S_AXI_RVALID && S_AXI_RREADY) begin
                S_AXI_RVALID <= 1'b0;
            end
        end
    end

    assign pl_led = {hb_tog, (gquad_reg != 16'd0), mc_en_reg, done_reg};

endmodule
