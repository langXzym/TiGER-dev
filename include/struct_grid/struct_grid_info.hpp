#pragma once

#include <iomanip>
#include <iostream>

namespace TiGER {
namespace Extrude {
// ======================================================================
// =================== (新增) 统一报告系统的数据结构 ===================
// ======================================================================

/**
 * @brief (最终版) 枚举所有可能的拉伸终止原因。
 */
enum class TerminationReason {
    COMPLETED,         // 成功完成所有请求的层。
    NEGATIVE_JACOBIAN, // 单元雅可比为负 (单元翻转)。
    ZERO_JACOBIAN,     // 单元雅可比为零 (单元退化为平面)。
    SKEW_JACOBIAN,     // 单元雅可比值正负不一 (单元严重扭曲)。
    SKEWNESS_ANGLE,    // 单元的最小内角低于阈值。
    ASPECT_RATIO,      // 单元的长宽比超过阈值。
    SOLVER_FAILURE,    // 底层数学求解器未能收敛。
    PROJECTION_ERROR,  // 将点投影到约束曲面时失败。
    UNKNOWN            // 未知的其他错误。
};

/**
 * @brief (最终版) 用于描述单个单元失败信息的结构体。
 */
struct ElementFailureInfo {
    TerminationReason reason;
    int element_indices[3] = {-1, -1, -1}; // 存储失败单元的 {i, j, k} 索引
    double actual_value = 0.0;             // 质量检查的实际计算值
    double threshold_value = 0.0;          // 设定的阈值
};

/**
 * @brief (最终版) 标准化的拉伸报告结构体，能够包含多个失败信息。
 */
struct ExtrusionReport {
    bool terminated_early = false;
    int successful_layers = 0;
    std::vector<ElementFailureInfo> failures; // 存储所有失败信息的数组

    /**
     * @brief (最终版) 打印报告的辅助函数。
     * @note (核心修改) 这里只保留函数声明，实现将移至 .cpp 文件。
     */
    void print() const
    {
        std::cout << "\n--- 拉伸操作报告 ---\n";
        std::cout << "成功生成的层数: " << successful_layers << std::endl;
        if (terminated_early) {
            std::cout << "状态: 提前终止\n";
            std::cout << "在尝试生成第 " << successful_layers + 1 << " 层时，发现 "
                      << failures.size() << " 个质量问题：\n";

            for (const auto &failure : failures) {
                std::string reason_str;
                switch (failure.reason) {
                    case TerminationReason::NEGATIVE_JACOBIAN:
                        reason_str = "雅可比为负";
                        break;
                    case TerminationReason::ZERO_JACOBIAN:
                        reason_str = "雅可比为零";
                        break;
                    case TerminationReason::SKEW_JACOBIAN:
                        reason_str = "雅可比扭曲";
                        break;
                    case TerminationReason::SKEWNESS_ANGLE:
                        reason_str = "最小内角不满足";
                        break;
                    case TerminationReason::ASPECT_RATIO:
                        reason_str = "长宽比不满足";
                        break;
                    case TerminationReason::SOLVER_FAILURE:
                        reason_str = "求解器失败";
                        break;
                    case TerminationReason::PROJECTION_ERROR:
                        reason_str = "投影失败";
                        break;
                    default:
                        reason_str = "未知原因";
                        break;
                }
                std::cout << "  - 单元 (i,j,k)=(" << failure.element_indices[0] << ","
                          << failure.element_indices[1] << "," << failure.element_indices[2]
                          << "), 原因: " << reason_str;
                if (failure.reason == TerminationReason::SKEWNESS_ANGLE ||
                    failure.reason == TerminationReason::ASPECT_RATIO) {
                    std::cout << " (实际值: " << std::fixed << std::setprecision(2)
                              << failure.actual_value << ", 阈值: " << failure.threshold_value
                              << ")";
                }
                std::cout << std::endl;
            }
        } else {
            std::cout << "状态: 成功完成所有请求的层数。\n";
        }
        std::cout << "--------------------" << std::endl;
    }
};

/**
 * @brief 描述一个块的邻接信息
 */
struct BlockAdjacencyInfo {
    int neighbor_block_index;
    int neighbor_edge_index;
    bool is_reversed;

    // --- 新增字段以支持部分边界连接 ---
    //-1 代表连接整条边, 否则代表连接的起止索引
    int start_index = -1; 
    int end_index = -1;
    int neighbor_start_index = -1;
    int neighbor_end_index = -1;
};

/**
 * @brief 【C++11/14 兼容版】用于替代 std::optional<BlockAdjacencyInfo>
 */
struct OptionalBlockAdjacencyInfo {
    bool has_value = false;
    BlockAdjacencyInfo info;
};

/**
 * @brief (最终版) 多块结构化曲面的核心数据结构
 */
struct MultiBlockSurface {
    std::vector<surfacemesh> blocks;

    /**
     * @brief 【已修改】使用自定义的 optional 结构体
     */
    std::vector<std::array<OptionalBlockAdjacencyInfo, 4>> connectivity;
};
} // namespace Extrude
} // namespace TiGER
