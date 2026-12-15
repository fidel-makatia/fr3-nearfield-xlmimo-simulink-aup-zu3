`timescale 1ns / 1ps
// ============================================================================
//  tb_nearfield_controller.sv — Cycle-Accurate Vivado XSim Verification of
//  Simulink HDL Coder `NearField_Focus_DUT.v` across all 80 commands x 64
//  XL-MIMO columns (5,120 complex I/Q 15.0 GHz near-field precoder weights)
// ============================================================================

module tb_nearfield_controller;

    localparam int N_CMDS = 80;
    localparam int N_COLS = 64;

    logic clk = 1'b0;
    always #2.5 clk = ~clk;

    logic               reset;
    logic               valid_in;
    logic [5:0]         elem_idx_u6;
    logic signed [15:0] g_lin_s16;
    logic signed [15:0] g_quad_s16;
    logic               mc_en;

    wire                ce_out;
    wire                valid_out;
    wire  [7:0]         phase_addr_u8;
    wire  signed [15:0] w_real_s16;
    wire  signed [15:0] w_imag_s16;

    NearField_Focus_DUT dut (
        .clk           (clk),
        .reset         (reset),
        .clk_enable    (1'b1),
        .valid_in      (valid_in),
        .elem_idx_u6   (elem_idx_u6),
        .g_lin_s16     (g_lin_s16),
        .g_quad_s16    (g_quad_s16),
        .mc_en         (mc_en),
        .ce_out        (ce_out),
        .valid_out     (valid_out),
        .phase_addr_u8 (phase_addr_u8),
        .w_real_s16    (w_real_s16),
        .w_imag_s16    (w_imag_s16)
    );

    int glin_vec [0:N_CMDS-1];
    int gquad_vec[0:N_CMDS-1];
    int mcen_vec [0:N_CMDS-1];
    int exp_addr [0:N_CMDS*N_COLS-1];
    int exp_wre  [0:N_CMDS*N_COLS-1];
    int exp_wim  [0:N_CMDS*N_COLS-1];

    int fd, dummy_c, dummy_s, dummy_u;
    real dummy_th, dummy_r;
    string hdr;
    int out_idx = 0;
    int err_cnt = 0;

    initial begin
        fd = $fopen("../02_sionna_nearfield/export/nearfield_80cmd_stimulus.csv", "r");
        if (fd == 0) begin $display("FATAL: missing stimulus csv"); $finish(1); end
        void'($fgets(hdr, fd));
        for (int c = 0; c < N_CMDS; c++) begin
            void'($fscanf(fd, "%d,%d,%d,%f,%f,%d,%d,%d\n",
                dummy_c, dummy_s, dummy_u, dummy_th, dummy_r, glin_vec[c], gquad_vec[c], mcen_vec[c]));
        end
        $fclose(fd);

        fd = $fopen("../02_sionna_nearfield/export/golden_addr_80x64.csv", "r");
        for (int i = 0; i < N_CMDS*N_COLS; i++) begin
            void'($fscanf(fd, "%d", exp_addr[i]));
            void'($fgetc(fd));
        end
        $fclose(fd);

        fd = $fopen("../02_sionna_nearfield/export/golden_wre_80x64.csv", "r");
        for (int i = 0; i < N_CMDS*N_COLS; i++) begin
            void'($fscanf(fd, "%d", exp_wre[i]));
            void'($fgetc(fd));
        end
        $fclose(fd);

        fd = $fopen("../02_sionna_nearfield/export/golden_wim_80x64.csv", "r");
        for (int i = 0; i < N_CMDS*N_COLS; i++) begin
            void'($fscanf(fd, "%d", exp_wim[i]));
            void'($fgetc(fd));
        end
        $fclose(fd);

        reset       = 1'b1;
        valid_in    = 1'b0;
        elem_idx_u6 = 6'd0;
        g_lin_s16   = 16'sd0;
        g_quad_s16  = 16'sd0;
        mc_en       = 1'b1;

        repeat (6) @(posedge clk);
        @(negedge clk);
        reset = 1'b0;

        for (int c = 0; c < N_CMDS; c++) begin
            for (int k = 0; k < N_COLS; k++) begin
                @(negedge clk);
                valid_in    = 1'b1;
                elem_idx_u6 = k[5:0];
                g_lin_s16   = glin_vec[c][15:0];
                g_quad_s16  = gquad_vec[c][15:0];
                mc_en       = (mcen_vec[c] != 0);
            end
        end

        @(negedge clk);
        valid_in = 1'b0;
        repeat (20) @(posedge clk);

        $display("[XSIM-NF] Verified %0d / %0d complex weights | Bit Mismatches = %0d",
                 out_idx, N_CMDS*N_COLS, err_cnt);
        if (out_idx != N_CMDS*N_COLS || err_cnt != 0) begin
            $display("FAIL: XSIM bit-exact check failed!");
            $finish(1);
        end
        $display("PASS: 100.00%% BIT-EXACT NEAR-FIELD RTL MATCH!");
        $finish(0);
    end

    always @(posedge clk) begin
        if (!reset && valid_out) begin
            if (out_idx < N_CMDS*N_COLS) begin
                if (int'(phase_addr_u8) !== exp_addr[out_idx] ||
                    int'(w_real_s16)    !== exp_wre[out_idx]  ||
                    int'(w_imag_s16)    !== exp_wim[out_idx]) begin
                    if (err_cnt < 10)
                        $display("MISMATCH @ %0d: got(%0d,%0d,%0d) exp(%0d,%0d,%0d)",
                            out_idx, phase_addr_u8, w_real_s16, w_imag_s16,
                            exp_addr[out_idx], exp_wre[out_idx], exp_wim[out_idx]);
                    err_cnt++;
                end
            end
            out_idx++;
        end
    end

endmodule
