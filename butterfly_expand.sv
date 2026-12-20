// ============================================================================
// 模块名称: butterfly_expand
// 功能描述: 纯组合逻辑正蝶形扩散网络（2x2 交换开关型，方案 A）
//
// 已确认设计约束:
//   1. 参数化位宽 DATA_W 与通道数 N（默认要求 N 为 2 的幂：1、2、4、8 等）。
//   2. 纯组合逻辑实现，无时钟与复位端口。
//   3. 控制信号生成: 输出端每个有效通道 j 计算排他性前缀和 m_j，并取控制字
//      ctrl_j = m_j ^ j。
//   4. 开关控制裁决: 控制包裹 (valid, ctrl) 从输出端（跨距 1，比特 0）向输入端
//      （跨距 N/2，比特 S-1）逆向回传；每个 2x2 开关若单边有效则取有效侧的
//      控制比特，若两边都有效则两侧控制比特一致，若两边都无效则保持直通（0）。
//   5. 数据正向扩散: data_i 从输入端（跨距 N/2）向输出端（跨距 1）正向穿过
//      各 2x2 开关，直接复用逆向回传得到的开关控制状态。
//   6. 无效输出处理: 当 mask_i[j] == 0 时，对应输出通道 data_o[j] 必须清零。
//   7. 退化参数处理: 注意单独考虑 N == 1 时的情况，防止 $clog2(1) == 0 造成
//      位宽声明错误。
//
// 推荐边界自测向量（以 N = 8 为例）:
//   - 全 0 掩码: 8'b0000_0000
//   - 全 1 掩码: 8'b1111_1111
//   - 单比特 LSB: 8'b0000_0001
//   - 单比特 MSB: 8'b1000_0000
//   - 奇偶交替: 8'b1010_1010
//   - 课堂示例: 8'b1011_0010
//   - 退化参数例化编译检查: N = 1
// ============================================================================

module butterfly_expand #(
    // 通道数（要求为 2 的幂：1、2、4、8 等）
    parameter int N      = 8,
    // 单个数据元素的位宽
    parameter int DATA_W = 8
) (
    // 目标输出有效掩码：mask_i[j] 为 1 表示输出通道 j 需要接收有效数据
    input  logic [N-1:0]             mask_i,
    // 低位紧凑对齐的输入数据：第 k 个有效数据位于 data_i[k]
    input  logic [N-1:0][DATA_W-1:0] data_i,
    // 扩散后的输出数据：无效通道（mask_i[j] == 0）必须清零输出
    output logic [N-1:0][DATA_W-1:0] data_o
);

    generate
        // 边界条件
        if(N == 1) begin: genblk_n1
            assign  data_o[0] = {DATA_W{mask_i[0]}} & data_i[0];
        end
        else begin: genblk_nn
            localparam int STAGES = $clog2(N);
            localparam int SUM_W  = STAGES + 1;
            logic   [STAGES:0]      bit_sum;
            logic   [N-1:0][STAGES:0]       prefix_sum;
            logic   [N-1:0][STAGES-1:0]     dst_id;
            logic   [N-1:0][STAGES-1:0]     ctrl;

            logic   [STAGES:0][N-1:0]               mask_inter;
            logic   [STAGES:0][N-1:0][DATA_W-1:0]   data_inter;
            logic   [STAGES:0][N-1:0][STAGES-1:0]   ctrl_inter;

            // 包含自身的累计和最后一项即为 mask_i 中 1 的总数（消除原 bit_sum 循环误用 mask_i[0] 的 Bug）
            always_comb begin
                prefix_sum[0] = {{STAGES{1'b0}}, mask_i[0]};
                for(int i = 1; i < N; i = i + 1) begin
                    prefix_sum[i] = prefix_sum[i-1] + {{STAGES{1'b0}}, mask_i[i]};
                end
            end

            assign bit_sum = prefix_sum[N-1];

            // 为每个有效输入位置 i 查找其在输出端的目标通道 dst_id[i]
            always_comb begin
                for(int i = 0; i < N; i = i + 1) begin
                    dst_id[i] = '0; // 循环前赋默认值，消除 Latch 隐患
                    if(SUM_W'(i) < bit_sum) begin
                        for(int j = 0; j < N; j = j + 1) begin
                            if((mask_i[j] == 1'b1) && (prefix_sum[j] == (SUM_W'(i) + SUM_W'(1)))) begin
                                dst_id[i] = STAGES'(j);
                            end
                        end
                    end
                end
            end

            always_comb begin
                for(int i = 0; i < N; i = i + 1) begin
                    if(SUM_W'(i) < bit_sum) begin // 有效的数据，移位信号才是有效的
                        ctrl[i] = STAGES'(i) ^ dst_id[i];
                    end
                    else begin
                        ctrl[i] = '0;
                    end
                end
            end

            always_comb begin
                for(int i = 0; i < N; i = i + 1) begin
                    if(SUM_W'(i) < bit_sum) begin
                        mask_inter[0][i] = 1'b1;
                        data_inter[0][i] = data_i[i];
                        ctrl_inter[0][i] = ctrl[i]; // 修复：补齐下标 [i]
                    end
                    else begin
                        mask_inter[0][i] = 1'b0;
                        data_inter[0][i] = '0;
                        ctrl_inter[0][i] = '0;
                    end
                end
            end

            // 蝴蝶网络：跨距从 N/2 逐级减半到 1（控制位从最高位 STAGES-1 逐级走到最低位 0）
            for(genvar s = 0; s < STAGES; s = s + 1) begin: genblk_stage

                localparam int STRIDE     = 1 << (STAGES - 1 - s); // 本级蝶形跨距（N=8 时依次为 4, 2, 1）
                localparam int GROUPS     = 1 << s;                // 本级组数（N=8 时依次为 1, 2, 4）
                localparam int GROUP_SIZE = 1 << (STAGES - s);     // 每组总通道数（= 2 * STRIDE）
                localparam int PAIRS      = STRIDE;                // 每组内有多少个 2x2 交叉对

                for(genvar g = 0; g < GROUPS; g = g + 1) begin: genblk_group

                    for(genvar p = 0; p < PAIRS; p = p + 1) begin: genblk_pair
                        localparam int idx_a = g * GROUP_SIZE + p;
                        localparam int idx_b = idx_a + STRIDE; // 修复：先算 STRIDE 避免 + 优先级高于 << 的越界 Bug
                        logic          switch_en;

                        // 哪个 mask 有效，用哪个的；若都有效，两侧当前控制位必然相等
                        always_comb begin
                            case({mask_inter[s][idx_a], mask_inter[s][idx_b]})
                                2'b00:   switch_en = 1'b0; // 双无效保持直通
                                2'b01:   switch_en = ctrl_inter[s][idx_b][STAGES-1-s];
                                2'b10:   switch_en = ctrl_inter[s][idx_a][STAGES-1-s];
                                2'b11:   switch_en = ctrl_inter[s][idx_a][STAGES-1-s];
                                default: switch_en = 1'b0;
                            endcase
                        end

                        assign mask_inter[s+1][idx_a] = switch_en ? mask_inter[s][idx_b] : mask_inter[s][idx_a];
                        assign mask_inter[s+1][idx_b] = switch_en ? mask_inter[s][idx_a] : mask_inter[s][idx_b];

                        assign data_inter[s+1][idx_a] = switch_en ? data_inter[s][idx_b] : data_inter[s][idx_a];
                        assign data_inter[s+1][idx_b] = switch_en ? data_inter[s][idx_a] : data_inter[s][idx_b];

                        assign ctrl_inter[s+1][idx_a] = switch_en ? ctrl_inter[s][idx_b] : ctrl_inter[s][idx_a];
                        assign ctrl_inter[s+1][idx_b] = switch_en ? ctrl_inter[s][idx_a] : ctrl_inter[s][idx_b];

                    end

                end

            end

            // 修复：补齐最终输出连接（无效通道已在第 0 级清零并随 mask 一同路由）
            assign data_o = data_inter[STAGES];

        end
    endgenerate





endmodule