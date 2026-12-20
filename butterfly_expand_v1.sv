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

            logic   [N-1:0][STAGES-1:0]     excl_prefix_sum;
            logic   [N-1:0][STAGES-1:0]     inv_ctrl; 

            logic   [STAGES:0][N-1:0][DATA_W-1:0]   data_inter;

            always_comb begin
                excl_prefix_sum[0] = 'd0;
                for(int i = 1; i < N; i = i + 1) begin
                    excl_prefix_sum[i] = excl_prefix_sum[i-1] + STAGES'(mask_i[i-1]);
                end
            end

            always_comb begin 
                for(int i=0;i<N;i=i+1) begin
                    inv_ctrl[i] = mask_i[i] ? (excl_prefix_sum[i] ^ STAGES'(i)) : '0;
                end
            end

            // 逆传 switch_en
            logic   [STAGES-1:0][N/2-1:0]           inv_switch_en;
            logic   [STAGES:0][N-1:0]               inv_mask_inter;
            logic   [STAGES:0][N-1:0][STAGES-1:0]   inv_ctrl_inter;

            logic   [STAGES-1:0][N/2-1:0]           switch_en;

            // 接入逆向控制回传入口（s = 0 为输出端，跨距 1）与正向数据入口（s = 0 为输入端，跨距 N/2）
            assign inv_mask_inter[0] = mask_i;
            assign inv_ctrl_inter[0] = inv_ctrl;
            assign data_inter[0]     = data_i;

            for(genvar s=0; s < STAGES; s = s + 1) begin:   genblk_switch_stage
            
                localparam int STRIDE     = 1 << s;                // 本级蝶形跨距（N=8 时依次为 1, 2, 4）
                localparam int GROUPS     = 1 << (STAGES - 1 - s); // 本级组数（N=8 时依次为 4, 2, 1）
                localparam int GROUP_SIZE = 1 << (s + 1);          // 每组总通道数（= 2 * STRIDE）
                localparam int PAIRS      = STRIDE;                // 每组内有多少个 2x2 交叉对            
                
                for(genvar g=0; g < GROUPS; g = g + 1) begin:  genblk_switch_group

                    for(genvar p=0;p < PAIRS; p=p+1) begin: genblk_switch_pair
                        localparam int idx_a = g * GROUP_SIZE + p;
                        localparam int idx_b = idx_a + STRIDE; // 修复：先算 STRIDE 避免 + 优先级高于 << 的越界 Bug
                        localparam int switch_idx = g * PAIRS + p;

                        always_comb begin
                            case({inv_mask_inter[s][idx_a], inv_mask_inter[s][idx_b]})
                                2'b00:   inv_switch_en[s][switch_idx] = 1'b0; // 双无效保持直通
                                2'b01:   inv_switch_en[s][switch_idx] = inv_ctrl_inter[s][idx_b][s];
                                2'b10:   inv_switch_en[s][switch_idx] = inv_ctrl_inter[s][idx_a][s];
                                2'b11:   inv_switch_en[s][switch_idx] = inv_ctrl_inter[s][idx_a][s];
                                default: inv_switch_en[s][switch_idx] = 1'b0;
                            endcase
                        end


                        assign inv_mask_inter[s+1][idx_a] = inv_switch_en[s][switch_idx] ? inv_mask_inter[s][idx_b] : inv_mask_inter[s][idx_a];
                        assign inv_mask_inter[s+1][idx_b] = inv_switch_en[s][switch_idx] ? inv_mask_inter[s][idx_a] : inv_mask_inter[s][idx_b];
                        assign inv_ctrl_inter[s+1][idx_a] = inv_switch_en[s][switch_idx] ? inv_ctrl_inter[s][idx_b] : inv_ctrl_inter[s][idx_a];
                        assign inv_ctrl_inter[s+1][idx_b] = inv_switch_en[s][switch_idx] ? inv_ctrl_inter[s][idx_a] : inv_ctrl_inter[s][idx_b];
                    end

                end

            end

            // 将反向的inv_switch变为正向的
            always_comb begin
                for(int i=0;i<STAGES;i=i+1) begin
                    switch_en[i] = inv_switch_en[STAGES-1-i];
                end
            end

            // 蝴蝶网络：跨距从 N/2 逐级减半到 1（控制位从最高位 STAGES-1 逐级走到最低位 0）
            for(genvar s = 0; s < STAGES; s = s + 1) begin: genblk_data_stage

                localparam int STRIDE     = 1 << (STAGES - 1 - s); // 本级蝶形跨距（N=8 时依次为 4, 2, 1）
                localparam int GROUPS     = 1 << s;                // 本级组数（N=8 时依次为 1, 2, 4）
                localparam int GROUP_SIZE = 1 << (STAGES - s);     // 每组总通道数（= 2 * STRIDE）
                localparam int PAIRS      = STRIDE;                // 每组内有多少个 2x2 交叉对

                for(genvar g = 0; g < GROUPS; g = g + 1) begin: genblk_data_group

                    for(genvar p = 0; p < PAIRS; p = p + 1) begin: genblk_data_pair
                        localparam int idx_a = g * GROUP_SIZE + p;
                        localparam int idx_b = idx_a + STRIDE; // 修复：先算 STRIDE 避免 + 优先级高于 << 的越界 Bug
                        localparam int switch_idx = g * PAIRS + p;

                        assign data_inter[s+1][idx_a] = switch_en[s][switch_idx] ? data_inter[s][idx_b] : data_inter[s][idx_a];
                        assign data_inter[s+1][idx_b] = switch_en[s][switch_idx] ? data_inter[s][idx_a] : data_inter[s][idx_b];



                    end

                end

            end

            always_comb begin
                for(int i=0;i<N;i=i+1) begin
                    data_o[i] = data_inter[STAGES][i] & {DATA_W{mask_i[i]}};
                end
            end

        end
    endgenerate





endmodule