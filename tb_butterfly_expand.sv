// ============================================================================
// 文件名称: tb_butterfly_expand.sv
// 功能描述: butterfly_expand 纯黑盒自检 Testbench
//
// 覆盖配置:
//   - N = 1,  DATA_W = 8  : 全部 2 种掩码穷举 + 随机载荷
//   - N = 2,  DATA_W = 8  : 全部 4 种掩码穷举 + 随机载荷
//   - N = 4,  DATA_W = 8  : 全部 16 种掩码穷举 + 随机载荷
//   - N = 8,  DATA_W = 8  : 定向边界用例（含 8'b1011_0010 示例）+ 全部 256 种掩码穷举 + 500 组随机载荷
//   - N = 8,  DATA_W = 1  : 全部 256 种掩码穷举（单比特 pdep 场景）+ 200 组随机载荷
//   - N = 16, DATA_W = 16 : 定向边界用例 + 2000 组随机掩码与随机载荷
//
// 校验特性:
//   - 采用 4 态严格比较 (!==)，可捕获 X/Z 传播与未清零的无效通道。
//   - 随机载荷会同时向未使用的紧凑高位 data_i[k] (k >= popcount) 填入随机非零干扰值。
//   - 纯黑盒端口驱动，不依赖 DUT 内部信号名，后续切换逆向回传/其他方案可直接复用。
//
// 推荐仿真命令:
//   Verilator (5.x): verilator --binary --timing -Wall -Wno-UNOPTFLAT butterfly_expand.sv tb_butterfly_expand.sv -o simv && ./obj_dir/simv
//   VCS            : vcs -sverilog -timescale=1ns/1ps butterfly_expand.sv tb_butterfly_expand.sv -o simv && ./simv
//   Xcelium        : xrun -sv butterfly_expand.sv tb_butterfly_expand.sv
//   Questa         : vlog -sv butterfly_expand.sv tb_butterfly_expand.sv && vsim -c -do "run -all; quit" tb_butterfly_expand
// ============================================================================

`timescale 1ns/1ps

// ----------------------------------------------------------------------------
// 单组参数化自检器模块
// ----------------------------------------------------------------------------
module butterfly_expand_checker #(
    parameter int N          = 8,
    parameter int DATA_W     = 8,
    parameter bit EXHAUSTIVE = 1'b1,
    parameter int NUM_RAND   = 200
) (
    output logic        done,
    output logic [31:0] pass_cnt,
    output logic [31:0] err_cnt
);

    logic [N-1:0]             mask_i;
    logic [N-1:0][DATA_W-1:0] data_i;
    logic [N-1:0][DATA_W-1:0] data_o;

    // 实例化待测模块
    butterfly_expand #(
        .N      (N),
        .DATA_W (DATA_W)
    ) u_dut (
        .mask_i (mask_i),
        .data_i (data_i),
        .data_o (data_o)
    );

    // 黄金参考模型：按 mask_i 从 LSB 到 MSB 顺序将紧凑输入分发至有效通道，其余清零
    function automatic logic [N-1:0][DATA_W-1:0] calc_golden(
        input logic [N-1:0]             m,
        input logic [N-1:0][DATA_W-1:0] d
    );
        logic [N-1:0][DATA_W-1:0] exp;
        int k;
        exp = '0;
        k   = 0;
        for (int j = 0; j < N; j++) begin
            if (m[j]) begin
                exp[j] = d[k];
                k++;
            end
        end
        return exp;
    endfunction

    // 生成任意位宽的随机元素数组（同时填充所有通道，用于检测无效高位干扰是否泄露）
    task automatic fill_random_data(
        output logic [N-1:0][DATA_W-1:0] d
    );
        logic [31:0] r;
        d = '0;
        for (int i = 0; i < N; i++) begin
            for (int w = 0; w < DATA_W; w += 32) begin
                r = $urandom();
                for (int b = 0; b < 32; b++) begin
                    if ((w + b) < DATA_W) begin
                        d[i][w + b] = r[b];
                    end
                end
            end
        end
    endtask

    // 生成可读性强的非零定向测试数据（如 DATA_W=8 时为 0x11, 0x22, 0x33, ...）
    task automatic fill_directed_data(
        output logic [N-1:0][DATA_W-1:0] d
    );
        logic [31:0] val;
        d = '0;
        for (int i = 0; i < N; i++) begin
            if (DATA_W == 1) begin
                d[i] = '1;
            end else begin
                val = 32'(i + 1) * 32'h11;
                for (int b = 0; b < DATA_W; b++) begin
                    d[i][b] = val[b % 32];
                end
            end
        end
    endtask

    // 生成任意通道数的随机掩码
    task automatic fill_random_mask(
        output logic [N-1:0] m
    );
        logic [31:0] r;
        m = '0;
        for (int w = 0; w < N; w += 32) begin
            r = $urandom();
            for (int b = 0; b < 32; b++) begin
                if ((w + b) < N) begin
                    m[w + b] = r[b];
                end
            end
        end
    endtask

    // 驱动并校验单组向量
    task automatic check_one(
        input logic [N-1:0]             m,
        input logic [N-1:0][DATA_W-1:0] d,
        input string                    tag
    );
        logic [N-1:0][DATA_W-1:0] exp;
        mask_i = m;
        data_i = d;
        #1;
        exp = calc_golden(m, d);
        if (data_o !== exp) begin
            err_cnt = err_cnt + 32'd1;
            if (err_cnt <= 32'd10) begin
                $display("[FAIL][N=%0d,W=%0d][%s] mask=%b", N, DATA_W, tag, m);
                for (int j = N - 1; j >= 0; j--) begin
                    if (data_o[j] !== exp[j]) begin
                        $display("  ch[%0d]: got=0x%0h exp=0x%0h (mask=%b)", j, data_o[j], exp[j], m[j]);
                    end
                end
            end
        end else begin
            pass_cnt = pass_cnt + 32'd1;
        end
    endtask

    // 主测试流程
    initial begin : proc_test
        localparam logic [7:0] DEMO_MASK = 8'b1011_0010;
        logic [N-1:0]             m_tmp;
        logic [N-1:0][DATA_W-1:0] d_tmp;
        int                       total_masks;

        done     = 1'b0;
        pass_cnt = 32'd0;
        err_cnt  = 32'd0;
        mask_i   = '0;
        data_i   = '0;
        #1;

        fill_directed_data(d_tmp);

        // 1. 定向边界用例
        // 1.1 全 0 掩码
        m_tmp = '0;
        check_one(m_tmp, d_tmp, "all_zero");

        // 1.2 全 1 掩码
        m_tmp = '1;
        check_one(m_tmp, d_tmp, "all_one");

        // 1.3 仅 LSB 为 1
        m_tmp    = '0;
        m_tmp[0] = 1'b1;
        check_one(m_tmp, d_tmp, "lsb_only");

        // 1.4 仅 MSB 为 1
        m_tmp      = '0;
        m_tmp[N-1] = 1'b1;
        check_one(m_tmp, d_tmp, "msb_only");

        // 1.5 奇偶交替 (奇数位为 1)
        m_tmp = '0;
        for (int j = 0; j < N; j++) m_tmp[j] = ((j % 2) == 1);
        check_one(m_tmp, d_tmp, "alt_odd");

        // 1.6 奇偶交替 (偶数位为 1)
        m_tmp = '0;
        for (int j = 0; j < N; j++) m_tmp[j] = ((j % 2) == 0);
        check_one(m_tmp, d_tmp, "alt_even");

        // 1.7 首尾两位同时为 1
        m_tmp      = '0;
        m_tmp[0]   = 1'b1;
        m_tmp[N-1] = 1'b1;
        check_one(m_tmp, d_tmp, "both_ends");

        // 1.8 课堂示例掩码 8'b1011_0010（按位安全映射至任意 N）
        m_tmp = '0;
        for (int j = 0; j < N; j++) begin
            m_tmp[j] = (j < 8) ? DEMO_MASK[j] : 1'b0;
        end
        check_one(m_tmp, d_tmp, "class_demo");

        if (N == 8 && DATA_W == 8) begin
            $write("[DEMO][N=8,W=8] mask=%b -> ch7..ch0:", mask_i);
            for (int j = N - 1; j >= 0; j--) begin
                $write(" %02h", data_o[j]);
            end
            $display("");
        end

        // 2. 掩码穷举（针对中小规模 N）
        if (EXHAUSTIVE) begin
            if (N > 12) begin
                $fatal(1, "[TB ERROR] N=%0d is too large for exhaustive sweep!", N);
            end
            total_masks = 1 << N;
            for (int m_idx = 0; m_idx < total_masks; m_idx++) begin
                m_tmp = '0;
                for (int j = 0; j < N; j++) m_tmp[j] = m_idx[j];
                fill_random_data(d_tmp);
                check_one(m_tmp, d_tmp, "exhaustive");
            end
        end

        // 3. 随机掩码与随机干扰载荷压测
        for (int t = 0; t < NUM_RAND; t++) begin
            fill_random_mask(m_tmp);
            fill_random_data(d_tmp);
            check_one(m_tmp, d_tmp, "rand");
        end

        $display("[DONE][N=%0d,W=%0d] pass=%0d err=%0d", N, DATA_W, pass_cnt, err_cnt);
        done = 1'b1;
    end

endmodule


// ----------------------------------------------------------------------------
// 顶层 Testbench：并发拉起 6 组配置并汇总结果
// ----------------------------------------------------------------------------
module tb_butterfly_expand;

    localparam int NUM_CFGS = 6;

    logic [NUM_CFGS-1:0] done;
    logic [NUM_CFGS-1:0][31:0] pass_cnt;
    logic [NUM_CFGS-1:0][31:0] err_cnt;

    butterfly_expand_checker #(.N(1),  .DATA_W(8),  .EXHAUSTIVE(1'b1), .NUM_RAND(50))   u_n1_w8   (.done(done[0]), .pass_cnt(pass_cnt[0]), .err_cnt(err_cnt[0]));
    butterfly_expand_checker #(.N(2),  .DATA_W(8),  .EXHAUSTIVE(1'b1), .NUM_RAND(100))  u_n2_w8   (.done(done[1]), .pass_cnt(pass_cnt[1]), .err_cnt(err_cnt[1]));
    butterfly_expand_checker #(.N(4),  .DATA_W(8),  .EXHAUSTIVE(1'b1), .NUM_RAND(200))  u_n4_w8   (.done(done[2]), .pass_cnt(pass_cnt[2]), .err_cnt(err_cnt[2]));
    butterfly_expand_checker #(.N(8),  .DATA_W(8),  .EXHAUSTIVE(1'b1), .NUM_RAND(500))  u_n8_w8   (.done(done[3]), .pass_cnt(pass_cnt[3]), .err_cnt(err_cnt[3]));
    butterfly_expand_checker #(.N(8),  .DATA_W(1),  .EXHAUSTIVE(1'b1), .NUM_RAND(200))  u_n8_w1   (.done(done[4]), .pass_cnt(pass_cnt[4]), .err_cnt(err_cnt[4]));
    butterfly_expand_checker #(.N(16), .DATA_W(16), .EXHAUSTIVE(1'b0), .NUM_RAND(2000)) u_n16_w16 (.done(done[5]), .pass_cnt(pass_cnt[5]), .err_cnt(err_cnt[5]));

    initial begin : proc_summary
        logic [31:0] total_pass;
        logic [31:0] total_err;

        #1;
        wait (&done === 1'b1);

        total_pass = 32'd0;
        total_err  = 32'd0;
        for (int i = 0; i < NUM_CFGS; i++) begin
            total_pass = total_pass + pass_cnt[i];
            total_err  = total_err  + err_cnt[i];
        end

        $display("============================================================");
        $display("SUMMARY: total_pass=%0d, total_err=%0d", total_pass, total_err);
        $display("============================================================");

        if (total_err != 32'd0) begin
            $fatal(1, "TEST FAILED with %0d error(s)!", total_err);
        end else begin
            $display("ALL TESTS PASSED!");
            $finish;
        end
    end

endmodule