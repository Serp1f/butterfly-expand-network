// ============================================================================
// 文件名称: butterfly_expand_xor.sv
// 模块名称: butterfly_expand
// 功能描述: 纯组合逻辑正蝶形扩散网络（方案 A，2x2 交换开关 + 逆向纯前缀异或控制）
//
// 与 baseline (butterfly_expand.sv, m_j ^ j 加法前缀版) 的关系:
//   - 参数与端口完全一致，可直接替换接入 tb_butterfly_expand.sv 做黑盒验证。
//   - 注意: 两个文件均定义 module butterfly_expand，仿真/综合时请分开传入，
//     不要放在同一条编译命令中同时读取。
//
// 核心原理（零加法器）:
//   1. 控制面逆向回传（s = 0 -> STAGES-1，跨距 STRIDE = 1 -> 2 -> ... -> N/2）:
//      - 采用奇偶子网分组（共 GROUPS = 1 << s 个子网，每子网 PAIRS 个 2x2 开关）：
//          idx_a = p * (2 * STRIDE) + g
//          idx_b = idx_a + STRIDE
//      - 每个子网内按 p 递增计算配对奇偶 pair_parity[p] = valid_a ^ valid_b，
//        经 Hillis-Steele / Kogge-Stone 并行前缀异或树得到排他性前缀异或 px_a[p]。
//      - 开关裁决（与 m_j ^ j 版逐位等价）:
//          valid_a == 1            -> sw = px_a[p]
//          valid_a == 0, valid_b=1 -> sw = ~px_a[p]
//          两端均无效 (00)          -> sw = 1'b0 (直通)
//        (双有效 11 时，b 端需求 (~px_a) ^ 1 == px_a，与 a 端完全一致，无冲突)
//      - 仅回传 1-bit valid 信号至下一级（最后一级不再产生死逻辑 inv_mask_inter[STAGES]）。
//   2. 数据面正向扩散（s = 0 -> STAGES-1，跨距 STRIDE = N/2 -> ... -> 1）:
//      - 使用同一套奇偶子网分组与 switch_idx，直接倒序读取 inv_switch_en[EFF_S][switch_idx]。
//   3. 输出端门控清零:
//      - 直接由原始输入 mask_i[i] 门控清零无效输出通道，不增加控制关键路径延迟。
//
// 课堂示例速查（N = 8, mask_i = 8'b1011_0010）:
//   - s = 0 (STRIDE=1): inv_switch_en[0] = 4'b0101  // (0,1)=1,(2,3)=0,(4,5)=1,(6,7)=0
//   - s = 1 (STRIDE=2): inv_switch_en[1] = 4'b0010  // 奇偶编号: (0,2)=0,(4,6)=1,(1,3)=0,(5,7)=0
//   - s = 2 (STRIDE=4): inv_switch_en[2] = 4'b1110  // (0,4)=0,(1,5)=1,(2,6)=1,(3,7)=1
// ============================================================================

module butterfly_expand #(
    // 通道数（要求为 2 的幂：1, 2, 4, 8, ...）
    parameter int N      = 8,
    // 单个数据元素的位宽
    parameter int DATA_W = 8
) (
    // 目标输出有效掩码：mask_i[j] 为 1 表示输出通道 j 需要接收有效数据
    input  logic [N-1:0]             mask_i,
    // 低位紧凑对齐的输入数据：第 k 个有效数据位于 data_i[k]
    input  logic [N-1:0][DATA_W-1:0] data_i,
    // 扩散后的输出数据：无效通道（mask_i[j] == 0）清零输出
    output logic [N-1:0][DATA_W-1:0] data_o
);

    generate
        // 退化边界处理：N == 1 时无蝶形级，避免 $clog2(1) == 0 造成负位宽
        if (N == 1) begin : genblk_n1
            assign data_o[0] = {DATA_W{mask_i[0]}} & data_i[0];
        end else begin : genblk_nn
            localparam int STAGES = $clog2(N);
            localparam int HALF_N = N / 2;

            // 各级 2x2 开关交叉使能：第一维按逆向级号 s (0=跨距1 .. STAGES-1=跨距N/2) 索引
            logic [STAGES-1:0][HALF_N-1:0]      inv_switch_en;
            // 逆向控制路径仅传递 1-bit 有效位（最后一级出口无需再向后路由）
            logic [STAGES-1:0][N-1:0]           inv_mask_inter;
            // 正向数据路径各级中间连线：0=紧凑输入端，STAGES=稀疏输出端
            logic [STAGES:0][N-1:0][DATA_W-1:0] data_inter;

            // 接入逆向控制入口（输出端 mask_i）与正向数据入口（输入端 data_i）
            assign inv_mask_inter[0] = mask_i;
            assign data_inter[0]     = data_i;

            // ----------------------------------------------------------------
            // 1. 控制路径：逆向逐级前缀异或 + 1-bit 有效位路由
            //    s = 0 (STRIDE = 1) -> s = STAGES-1 (STRIDE = N/2)
            // ----------------------------------------------------------------
            for (genvar s = 0; s < STAGES; s = s + 1) begin : genblk_ctrl_stage
                localparam int STRIDE = 1 << s;                // 跨距: N=8 时为 1, 2, 4
                localparam int GROUPS = 1 << s;                // 奇偶子网数: N=8 时为 1, 2, 4
                localparam int PAIRS  = 1 << (STAGES - 1 - s); // 每子网开关数: N=8 时为 4, 2, 1

                for (genvar g = 0; g < GROUPS; g = g + 1) begin : genblk_ctrl_group
                    // 子网 g 内各开关 p 之前的排他性前缀异或
                    logic [PAIRS-1:0] px_a;

                    // 根据当前子网开关数 PAIRS 安全构建前缀异或，避免 $clog2(1) == 0 与死信号
                    if (PAIRS == 1) begin : genblk_px_single
                        // 最后一级（STRIDE = N/2）每组仅 1 对，左侧无元素，px_a 恒为 0
                        assign px_a[0] = 1'b0;
                    end else if (PAIRS == 2) begin : genblk_px_two
                        // 仅 2 对开关时，第 1 对的排他性前缀异或即第 0 对两输入之异或
                        localparam int p0_idx_a = g;
                        localparam int p0_idx_b = g + STRIDE;
                        assign px_a[0] = 1'b0;
                        assign px_a[1] = inv_mask_inter[s][p0_idx_a] ^ inv_mask_inter[s][p0_idx_b];
                    end else begin : genblk_px_multi
                        // PAIRS >= 4 时只需对前 PX_W = PAIRS - 1 对做包含性并行前缀异或，
                        // 再左移 1 位补 0 即得全部 PAIRS 位的排他性前缀异或（零冗余比特）
                        localparam int PX_W      = PAIRS - 1;
                        localparam int PX_STAGES = $clog2(PX_W);

                        logic [PX_W-1:0]              pair_parity;
                        logic [PX_STAGES:0][PX_W-1:0] px_tree;

                        // 计算前 PAIRS-1 对开关各自的有效位奇偶
                        for (genvar p = 0; p < PX_W; p = p + 1) begin : genblk_pair_parity
                            localparam int idx_a = p * (2 * STRIDE) + g;
                            localparam int idx_b = idx_a + STRIDE;
                            assign pair_parity[p] = inv_mask_inter[s][idx_a] ^ inv_mask_inter[s][idx_b];
                        end

                        assign px_tree[0] = pair_parity;

                        // Kogge-Stone / Hillis-Steele 并行前缀异或树（深度为 O(log PAIRS)）
                        for (genvar t = 0; t < PX_STAGES; t = t + 1) begin : genblk_px_lvl
                            localparam int DIST = 1 << t;
                            for (genvar p = 0; p < PX_W; p = p + 1) begin : genblk_px_bit
                                if (p >= DIST) begin : genblk_px_xor
                                    assign px_tree[t+1][p] = px_tree[t][p] ^ px_tree[t][p - DIST];
                                end else begin : genblk_px_pass
                                    assign px_tree[t+1][p] = px_tree[t][p];
                                end
                            end
                        end

                        // 包含性前缀异或左移 1 位并补 LSB=0 -> 排他性前缀异或
                        assign px_a = {px_tree[PX_STAGES], 1'b0};
                    end

                    // 生成本子网每个 2x2 开关使能，并路由有效位到下一级
                    for (genvar p = 0; p < PAIRS; p = p + 1) begin : genblk_ctrl_pair
                        localparam int idx_a      = p * (2 * STRIDE) + g;
                        localparam int idx_b      = idx_a + STRIDE;
                        localparam int switch_idx = g * PAIRS + p;

                        logic valid_a;
                        logic valid_b;
                        assign valid_a = inv_mask_inter[s][idx_a];
                        assign valid_b = inv_mask_inter[s][idx_b];

                        // 裁决开关: 双无效直通，单/双有效按排他性前缀异或决定是否交叉
                        assign inv_switch_en[s][switch_idx] =
                            valid_a ? px_a[p] : (valid_b ? ~px_a[p] : 1'b0);

                        // 仅在非最后一级将 1-bit valid 按开关结果送往下一级
                        if (s < STAGES - 1) begin : genblk_next_mask
                            assign inv_mask_inter[s+1][idx_a] =
                                inv_switch_en[s][switch_idx] ? valid_b : valid_a;
                            assign inv_mask_inter[s+1][idx_b] =
                                inv_switch_en[s][switch_idx] ? valid_a : valid_b;
                        end
                    end
                end
            end

            // ----------------------------------------------------------------
            // 2. 数据路径：正向逐级 2x2 交换扩散
            //    s = 0 (STRIDE = N/2) -> s = STAGES-1 (STRIDE = 1)
            //    复用与控制路径完全一致的奇偶分组与 switch_idx 映射
            // ----------------------------------------------------------------
            for (genvar s = 0; s < STAGES; s = s + 1) begin : genblk_data_stage
                localparam int EFF_S  = STAGES - 1 - s; // 对应的逆向控制级号（N=8: 2, 1, 0）
                localparam int STRIDE = 1 << EFF_S;     // 跨距: N=8 时为 4, 2, 1
                localparam int GROUPS = 1 << EFF_S;     // 奇偶子网数: N=8 时为 4, 2, 1
                localparam int PAIRS  = 1 << s;         // 每子网开关数: N=8 时为 1, 2, 4

                for (genvar g = 0; g < GROUPS; g = g + 1) begin : genblk_data_group
                    for (genvar p = 0; p < PAIRS; p = p + 1) begin : genblk_data_pair
                        localparam int idx_a      = p * (2 * STRIDE) + g;
                        localparam int idx_b      = idx_a + STRIDE;
                        localparam int switch_idx = g * PAIRS + p;

                        assign data_inter[s+1][idx_a] =
                            inv_switch_en[EFF_S][switch_idx] ? data_inter[s][idx_b] : data_inter[s][idx_a];
                        assign data_inter[s+1][idx_b] =
                            inv_switch_en[EFF_S][switch_idx] ? data_inter[s][idx_a] : data_inter[s][idx_b];
                    end
                end
            end

            // ----------------------------------------------------------------
            // 3. 输出门控：直接用原始 mask_i 清零无效通道（不等待控制回传）
            // ----------------------------------------------------------------
            for (genvar i = 0; i < N; i = i + 1) begin : genblk_out_gate
                assign data_o[i] = data_inter[STAGES][i] & {DATA_W{mask_i[i]}};
            end
        end
    endgenerate

endmodule