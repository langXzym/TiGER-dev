/**
 * @file tmeshsurf_opt.h
 * @author TaoranLiu
 * @brief 表面网格重网格化参数配置。
 * @version 0.2
 * @date 2025-09-21
 *
 * @copyright Copyright (c) 2025
 *
 */

#ifndef _TMESHSURF_OPT_H_
#define _TMESHSURF_OPT_H_

#include "common/parameters.h"
#include <array>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace TiGER {

/**
 * @brief 表面重网格化参数封装类。
 *
 * 该类继承自 APIPara，用于适配框架统一的参数设置/获取机制。
 * 它控制表面重网格化算法的行为，包括尺寸场生成、特征保持以及
 * 各类优化迭代参数。
 */
class TMeshSurfRemeshParameter : public APIPara {
public:
    /**
     * @brief 点投影回调函数。
     * 将输入点 (x,y,z) 投影到底层几何曲面上。
     * 参数形式：(in_x, in_y, in_z, out_x, out_y, out_z)
     */
    using ProjectionFunc = std::function<
        void(const double &, const double &, const double &, double &, double &, double &)>;

    /**
     * @brief 自定义尺寸场回调函数。
     * 查询空间中指定位置处的目标边长。
     * 参数形式：(x, y, z) -> target_length
     */
    using SizeFieldFunc = std::function<double(const double &, const double &, const double &)>;

public:
    /// @name 调试与日志
    /// @{

    /**
     * @brief 启用调试模式。
     * 若为 true，会将中间文件（如尺寸场、迭代结果）以及参数日志按时间戳写入磁盘。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_debug, TMeshSurfRemeshParameter, false)

    /**
     * @brief 日志详细级别。
     * 0 = 静默
     * 1 = 信息（标准进度输出）
     * 2 = 调试（输出更详细的算法步骤）
     * @default 1
     */
    DEFINE_SETTER(int, tremesh_log_level, TMeshSurfRemeshParameter, 1)
    /// @}

    /// @name 尺寸场参数（网格密度控制）
    /// @{

    /**
     * @brief 将尺寸参数按绝对值解释。
     * - false：尺寸参数（hmax、hmin 等）相对于包围盒对角线长度。
     * - true：尺寸参数采用绝对物理单位（如米、毫米）。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_absolute_size, TMeshSurfRemeshParameter, false)

    /**
     * @brief 自适应尺寸场拟合系数。
     * 控制网格尺寸对曲率的跟随程度，数值越小，高曲率区域生成的网格越密。
     * 当 absolute_size 为 false 时，该值相对于包围盒对角线长度。
     * @default 1e-3
     */
    DEFINE_SETTER(double, tremesh_eps, TMeshSurfRemeshParameter, 1e-3)

    /**
     * @brief 允许的最大边长。
     * 作为尺寸场的上界。
     * @default 0.1（包围盒对角线长度的 10%）
     */
    DEFINE_SETTER(double, tremesh_hmax, TMeshSurfRemeshParameter, 0.1)

    /**
     * @brief 允许的最小边长。
     * 作为尺寸场的下界，避免过度细化。
     * @default 0.001（包围盒对角线长度的 0.1%）
     */
    DEFINE_SETTER(double, tremesh_hmin, TMeshSurfRemeshParameter, 0.001)

    /**
     * @brief 尺寸场梯度（渐变率）控制。
     * 控制相邻区域之间单元尺寸变化的快慢。
     * - 1.0：不允许变化，即均匀网格。
     * - >1.0：允许逐渐过渡，典型取值为 1.1 - 1.3。
     * @default 1.2
     */
    DEFINE_SETTER(double, tremesh_hbeta, TMeshSurfRemeshParameter, 1.2)

    /**
     * @brief 尺寸场平滑迭代次数。
     * 用于平滑目标边长分布，使尺寸过渡更自然、网格质量更高。
     * @default 0
     */
    DEFINE_SETTER(int, tremesh_smooth_sf, TMeshSurfRemeshParameter, 0)

    /**
     * @brief 是否在每次交互步骤中都应用尺寸控制。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_all_size, TMeshSurfRemeshParameter, false)

    /**
     * @brief 是否将边界曲率信息加入尺寸场。
     * 若为 true，则会利用边界曲率信息参与尺寸场构造。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_boundary_curvature, TMeshSurfRemeshParameter, false)
    
    /**
     * @brief 自适应确定合并操作的次数
     */
    DEFINE_SETTER(bool, tremesh_b_ada_collapse, TMeshSurfRemeshParameter, false)



    /// @}

    /// @name 特征保持与几何约束
    /// @{

    /**
     * @brief 包络距离约束。
     * 控制结果网格相对原始曲面的最大允许偏移。
     * - -1：关闭。
     * - >0：开启（取相对值还是绝对值由 absolute_size 决定）。
     * @default -1
     */
    DEFINE_SETTER(double, tremesh_envelope_dis, TMeshSurfRemeshParameter, -1)

    /**
     * @brief 特征边检测角度阈值（单位：度）。
     * 二面角大于该阈值的边会被保留为特征线。
     * - -1：关闭自动检测。
     * - 取值范围：(0, 180)。
     * @default -1
     */
    DEFINE_SETTER(double, tremesh_feature_angle_, TMeshSurfRemeshParameter, -1)
    /// @}

    /// @name 重网格操作（算法迭代）
    /// @{

    /**
     * @brief 目标最小三角形角度（单位：度）。
     * 用于指导质量提升相关操作。
     * @default 10
     */
    DEFINE_SETTER(double, tremesh_target_min_angle, TMeshSurfRemeshParameter, 10);

    /**
     * @brief 全局重网格最大迭代轮数。
     * 每一轮通常包含 Split -> Collapse -> Swap -> Smooth 等操作。
     * @default 5
     */
    DEFINE_SETTER(int, tremesh_max_pass, TMeshSurfRemeshParameter, 5)

    /**
     * @brief 每轮中的边分裂迭代次数。
     * 用于细化那些长于目标长度的边。
     * @default 1
     */
    DEFINE_SETTER(int, tremesh_split_num, TMeshSurfRemeshParameter, 1)

    /**
     * @brief 每轮中的边塌缩迭代次数。
     * 用于合并那些短于目标长度的边。
     * @default 1
     */
    DEFINE_SETTER(int, tremesh_collapse_num, TMeshSurfRemeshParameter, 1)

    /**
     * @brief 是否在边塌缩时启用质量检查。
     * 若为 true，仅执行不会降低网格质量的塌缩操作。
     * @default true
     */
    DEFINE_SETTER(bool, tremesh_b_collapse_quality_check, TMeshSurfRemeshParameter, false);

    /**
     * @brief 每轮中的边交换迭代次数。
     * 用于优化顶点价和单元质量。
     * @default 1
     */
    DEFINE_SETTER(int, tremesh_swap_num, TMeshSurfRemeshParameter, 1)

    /**
     * @brief 每轮中的顶点平滑迭代次数。
     * 通过顶点重定位（通常为切向平滑）改善三角形形状。
     * @default 1
     */
    DEFINE_SETTER(int, tremesh_smooth_num, TMeshSurfRemeshParameter, 1)

    /**
     * @brief 是否并行执行重网格操作。
     * 若为 true，则对支持的步骤启用并行处理。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_parallel, TMeshSurfRemeshParameter, false)

    /**
     * @brief 后处理质量优化迭代次数。
     * 主循环结束后额外执行若干轮优化，以修复最差质量单元。
     * @default 0
     */
    DEFINE_SETTER(int, tremesh_quality_post_num, TMeshSurfRemeshParameter, 0)
    /// @}

    /// @name 高级约束与开关
    /// @{

     /**
     * @brief 是否使用 AABB 树进行空间查询。
     * 启用轴对齐包围盒树加速。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_use_AABB_tree, TMeshSurfRemeshParameter, false)

    /**
     * @brief 是否跳过相交检测。
     * 注意：开启后速度更快，但风险较高。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_no_inter_check, TMeshSurfRemeshParameter, false)

    /**
     * @brief 启用外部投影函数。
     * 若为 true，则必须设置 projection_fun。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_extern_projection, TMeshSurfRemeshParameter, false)

    /**
     * @brief 启用外部尺寸场函数。
     * 若为 true，则必须设置 size_function。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_extern_sizefield, TMeshSurfRemeshParameter, false)

    /**
     * @brief 启用按面片设置尺寸约束。
     * 若为 true，则使用 facet_size_pair。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_facet_size, TMeshSurfRemeshParameter, false)

    /**
     * @brief 启用按面片设置编号/数量约束。
     * 若为 true，则使用 facet_num_pair。
     * @default false
     */
    DEFINE_SETTER(bool, tremesh_b_facet_num, TMeshSurfRemeshParameter, false)

    /**
     * @brief 数量约束缩放因子。
     * 在指定目标单元数量时使用。
     * 取值范围：[0.1, 0.5]
     * @default 0.1
     */
    DEFINE_SETTER(double, tremesh_num_scale, TMeshSurfRemeshParameter, 0.1)

    /**
     * @brief 重复点去重阈值。
     * 在处理前，距离小于该阈值的顶点会被合并。
     * - -1：不去除重复点。
     * @default -1
     */
    DEFINE_SETTER(double, tremesh_duplicate_point_eps, TMeshSurfRemeshParameter, -1)

    /**
     * @brief 最大允许边长比。
     * 指三角形中最长边与最短边的比值。
     * - -1：不使用该约束。
     * @default -1
     */
    DEFINE_SETTER(double, tremesh_edge_ratio, TMeshSurfRemeshParameter, -1)

    /**
     * @brief 边长比角度约束。
     * - -1：不使用该约束。
     * @default -1
     */
    DEFINE_SETTER(double, tremesh_edge_ratio_angle, TMeshSurfRemeshParameter, -1)

    /**
     * @brief 应用边长比角度约束的迭代轮数。
     * @default 3
     */
    DEFINE_SETTER(int, tremesh_edge_ratio_angle_pass, TMeshSurfRemeshParameter, 3)
    /// @}

public:
    // ========================================================================
    // Non-Macro Members (Complex Types)
    // ========================================================================

    /**
     * @brief 自定义点投影回调。
     * 当 tremesh_b_extern_projection 为 true 时必须提供。
     */
    ProjectionFunc projection_fun = nullptr;

    /**
     * @brief 自定义尺寸场回调。
     * 当 tremesh_b_extern_sizefield 为 true 时必须提供。
     */
    SizeFieldFunc size_function = nullptr;

    /// @name 特征边数据
    /// @{

    /**
     * @brief 带特定 ID 的共形边。
     * 格式：{vertex_idx_1, vertex_idx_2, edge_id}
     * 这些边在拓扑上会被保留，并携带边 ID。
     */
    std::vector<std::array<int, 3>> conformal_edge_have_id;

    /**
     * @brief 共形边（保持拓扑）。
     * 表示一组必须在输出网格中存在的路径（顶点索引序列）。
     * 这些边的几何形状会被保留。
     */
    std::vector<std::vector<int>> conformal_edge;

    /**
     * @brief 受约束边（位置受限）。
     * 表示一组路径，其顶点必须落在对应曲线上，
     * 但拓扑结构可能发生变化（例如分裂）。
     */
    std::vector<std::vector<int>> constrained_edge;
    /// @}

    /// @name 面片约束
    /// @{

    /**
     * @brief 面片 ID 到目标尺寸的映射。
     * 形式：<Facet_ID, Target_Edge_Length>
     * 可用于为不同曲面片指定不同的目标网格尺寸。
     */
    std::vector<std::pair<int, double>> facet_size_pair;

    /**
     * @brief 面片 ID 到目标单元数量（近似值）的映射。
     * 形式：<Facet_ID, Target_Number_Of_Elements>
     */
    std::vector<std::pair<int, int>> facet_num_pair;
    /// @}

    /**
     * @brief 从日志文件加载参数。
     *
     * 读取由 writeRemeshParametersToLog 生成的日志文件（通常位于调试输出目录中），
     * 并用其中的内容填充当前对象。这对于复现问题或重新运行某组特定配置非常有用。
     *
     * @param logPath .log 文件路径。
     * @return true 表示解析成功。
     * @return false 表示文件无法打开。
     */
    bool loadFromLog(const std::string &logPath);
};

} // namespace TiGER

#endif // _TMESHSURF_OPT_H_