// ============================================================================
// 文件名称: butterfly_expand_mj_ks.sv
// 模块名称: butterfly_expand
// 功能描述: 纯组合逻辑正蝶形扩散网络（方案 A，2x2 交换开关 + m_j^j 并行前缀加法回传）
//
// 与其余三版实现的关系（消融实验专用）:
//   - 参数与端口与其他版本完全一致，可直接接入 tb_butterfly_expand.sv 做黑盒验证。
//   - 注意: 各版本均定义同名 module butterfly_expand，仿真/综合时请分开传入，
//     严禁在同一条编译命令中同时读取。
//   - 本文件与 butterfly_expand_v1.sv (mj_xor_j) 的唯一算法差异：
//     将行为级串行累加 excl_prefix_sum 替换为显式 Kogge-Stone 并行前缀加法树，
//     用于严格隔离“加法器行波链实现问题”与“m_j^j vs. 纯前缀异或控制算法差异”。
//
// 核心架构:
//   1. 输出端排他性前缀和 m_j（Kogge-Stone 并行前缀加法树，深度 log2(N)）:
//      - 仅对前 PS_W = N - 1 位 mask_i[0 .. N-2] 计算包含性前缀和，再右移 1 位补 0，
//        mask_i[N-1] 不进入加法树，且任意节点部分和不超过 N - 1，STAGES 位宽无溢出。
//      - 各节点采用统一 STAGES 位宽表示，低级节点的常数 0 高位会在综合 opt 阶段
//        被常数传播自动裁剪。
//   2. 控制字生成与逆向回传（s = 0 -> STAGES-1，跨距 STRIDE = 1 -> 2 -> ... -> N/2）:
//      - inv_ctrl[i] = mask_i[i] ? (excl_prefix_sum[i] ^ i) : 0
//      - 裁决规则：双无效直通 (0)，单边有效取有效侧 ctrl[s]，双有效两侧一致取其一。
//      - 最后一级出口（s == STAGES-1）不再生成死逻辑 inv_mask_inter / inv_ctrl_inter。
//   3. 数据正向扩散（s = 0 -> STAGES-1，跨距 STRIDE = N/2 -> ... -> 1）:
//      - 与逆向回传使用同一套连续块分组与 switch_idx 映射，直接倒序读取 inv_switch_en。
//   4. 输出端门控清零:
//      - 直接使用原始输入 mask_i[i] 门控清零无效输出通道，不增加控制回传关键路径。
//
// 兼容说明:
//   - 全文仅使用 generate + assign 纯结构化写法，零 always_comb / Latch 隐患。
//   - 如需送入 Yosys 0.23（不支持多维 packed 端口与 STAGES'(...)），请沿用此前
//     syn/rtl_compat/ 方式在副本中做等价扁平化，勿修改本原始文件。
//
// 课堂示例速查（N = 8, mask_i = 8'b1011_0010）:
//   - excl_prefix_sum[7:0] = {3, 3, 2, 1, 1, 1, 0, 0}
//   - inv_switch_en[0] (STRIDE=1, k=3..0) = 4'b0101
//   - inv_switch_en[1] (STRIDE=2, k=3..0) = 4'b0100
//   - inv_switch_en[2] (STRIDE=4, k=3..0) = 4'b1110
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

            // 输出端排他性前缀和 m_j 与初始控制字 inv_ctrl[j] = m_j ^ j
            logic [N-1:0][STAGES-1:0]           excl_prefix_sum;
            logic [N-1:0][STAGES-1:0]           inv_ctrl;

            // 逆向控制开关使能表（第一维按逆向级号 s: 0=跨距1 .. STAGES-1=跨距N/2）
            logic [STAGES-1:0][HALF_N-1:0]      inv_switch_en;
            // 逆向中间总线（最后一级无需继续向后路由，省去死逻辑 [STAGES]）
            logic [STAGES-1:0][N-1:0]           inv_mask_inter;
            logic [STAGES-1:0][N-1:0][STAGES-1:0] inv_ctrl_inter;

            // 正向数据中间总线（0=紧凑输入端，STAGES=稀疏输出端）
            logic [STAGES:0][N-1:0][DATA_W-1:0] data_inter;

            // ----------------------------------------------------------------
            // 1. 输出端排他性前缀和（Kogge-Stone 并行前缀加法树）
            // ----------------------------------------------------------------
            assign excl_prefix_sum[0] = '0;

            if (N == 2) begin : genblk_ps_n2
                // N == 2 时 STAGES == 1, PS_W == 1，单独处理以防 $clog2(1) == 0
                assign excl_prefix_sum[1] = mask_i[0];
            end else begin : genblk_ps_multi
                // 对前 PS_W = N-1 位做包含性前缀和；对 2 的幂 N >= 4，PS_STAGES 恒等于 STAGES
                localparam int PS_W      = N - 1;
                localparam int PS_STAGES = $clog2(PS_W);

                logic [PS_STAGES:0][PS_W-1:0][STAGES-1:0] ps_tree;

                // 树底初始化：1-bit mask_i[p] 零扩展为 STAGES 位（此时 STAGES >= 2，无零宽拼接）
                for (genvar p = 0; p < PS_W; p = p + 1) begin : genblk_ps_init
                    assign ps_tree[0][p] = {{(STAGES-1){1'b0}}, mask_i[p]};
                end

                // Kogge-Stone 并行前缀加法级联（深度 log2(N)，各节点部分和均 <= N-1，无溢出）
                for (genvar t = 0; t < PS_STAGES; t = t + 1) begin : genblk_ps_lvl
                    localparam int DIST = 1 << t;
                    for (genvar p = 0; p < PS_W; p = p + 1) begin : genblk_ps_node
                        if (p >= DIST) begin : genblk_ps_add
                            assign ps_tree[t+1][p] = ps_tree[t][p] + ps_tree[t][p - DIST];
                        end else begin : genblk_ps_pass
                            assign ps_tree[t+1][p] = ps_tree[t][p];
                        end
                    end
                end

                // 包含性前缀和整体移至通道 1 .. N-1（通道 0 已置 0）
                for (genvar i = 1; i < N; i = i + 1) begin : genblk_ps_out
                    assign excl_prefix_sum[i] = ps_tree[PS_STAGES][i - 1];
                end
            end

            // ----------------------------------------------------------------
            // 2. 生成输出端控制字 inv_ctrl[i] = mask_i[i] ? (m_i ^ i) : 0
            // ----------------------------------------------------------------
            for (genvar i = 0; i < N; i = i + 1) begin : genblk_inv_ctrl
                assign inv_ctrl[i] = mask_i[i] ? (excl_prefix_sum[i] ^ STAGES'(i)) : '0;
            end

            // 接入逆向控制入口（s = 0，跨距 1）与正向数据入口（s = 0，跨距 N/2）
            assign inv_mask_inter[0] = mask_i;
            assign inv_ctrl_inter[0] = inv_ctrl;
            assign data_inter[0]     = data_i;

            // ----------------------------------------------------------------
            // 3. 控制包裹逆向回传：s = 0 (STRIDE=1) -> s = STAGES-1 (STRIDE=N/2)
            // ----------------------------------------------------------------
            for (genvar s = 0; s < STAGES; s = s + 1) begin : genblk_switch_stage
                localparam int STRIDE     = 1 << s;                // 跨距: N=8 时为 1, 2, 4
                localparam int GROUPS     = 1 << (STAGES - 1 - s); // 组数: N=8 时为 4, 2, 1
                localparam int GROUP_SIZE = 1 << (s + 1);          // 每组通道数 (= 2 * STRIDE)
                localparam int PAIRS      = STRIDE;                // 每组开关数: N=8 时为 1, 2, 4

                for (genvar g = 0; g < GROUPS; g = g + 1) begin : genblk_switch_group
                    for (genvar p = 0; p < PAIRS; p = p + 1) begin : genblk_switch_pair
                        localparam int idx_a      = g * GROUP_SIZE + p;
                        localparam int idx_b      = idx_a + STRIDE;
                        localparam int switch_idx = g * PAIRS + p;

                        logic sw;
                        // 00 -> 0; 10/11 -> ctrl_a[s]; 01 -> ctrl_b[s]
                        assign sw = inv_mask_inter[s][idx_a] ? inv_ctrl_inter[s][idx_a][s] :
                                   (inv_mask_inter[s][idx_b] ? inv_ctrl_inter[s][idx_b][s] : 1'b0);

                        assign inv_switch_en[s][switch_idx] = sw;

                        // 仅在非最后一级继续将 (valid, ctrl) 路由至下一级
                        if (s < STAGES - 1) begin : genblk_next_ctrl
                            assign inv_mask_inter[s+1][idx_a] =
                                sw ? inv_mask_inter[s][idx_b] : inv_mask_inter[s][idx_a];
                            assign inv_mask_inter[s+1][idx_b] =
                                sw ? inv_mask_inter[s][idx_a] : inv_mask_inter[s][idx_b];
                            assign inv_ctrl_inter[s+1][idx_a] =
                                sw ? inv_ctrl_inter[s][idx_b] : inv_ctrl_inter[s][idx_a];
                            assign inv_ctrl_inter[s+1][idx_b] =
                                sw ? inv_ctrl_inter[s][idx_a] : inv_ctrl_inter[s][idx_b];
                        end
                    end
                end
            end

            // ----------------------------------------------------------------
            // 4. 数据正向扩散：s = 0 (STRIDE=N/2) -> s = STAGES-1 (STRIDE=1)
            //    与逆向阶段保持同一连续块分组与 switch_idx，直接倒序读取 inv_switch_en
            // ----------------------------------------------------------------
            for (genvar s = 0; s < STAGES; s = s + 1) begin : genblk_data_stage
                localparam int EFF_S      = STAGES - 1 - s;        // 对应逆向级号: N=8 时为 2, 1, 0
                localparam int STRIDE     = 1 << EFF_S;            // 跨距: N=8 时为 4, 2, 1
                localparam int GROUPS     = 1 << s;                // 组数: N=8 时为 1, 2, 4
                localparam int GROUP_SIZE = 1 << (STAGES - s);     // 每组通道数 (= 2 * STRIDE)
                localparam int PAIRS      = STRIDE;                // 每组开关数: N=8 时为 4, 2, 1

                for (genvar g = 0; g < GROUPS; g = g + 1) begin : genblk_data_group
                    for (genvar p = 0; p < PAIRS; p = p + 1) begin : genblk_data_pair
                        localparam int idx_a      = g * GROUP_SIZE + p;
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
            // 5. 输出门控：直接用原始 mask_i 清零无效通道（不等待控制回传）
            // ----------------------------------------------------------------
            for (genvar i = 0; i < N; i = i + 1) begin : genblk_out_gate
                assign data_o[i] = data_inter[STAGES][i] & {DATA_W{mask_i[i]}};
            end
        end
    endgenerate

endmodule