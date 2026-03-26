#pragma once

#include "../common/definitions.h"
#include "../../../include/liwgeom/geometry_data_struct.h"
#include <vector>
#include <array>
#include <memory>

namespace TiGER {
namespace Extrude {

// ======================================================================
// =================== Extrusion Parameter Structures ==================
// ======================================================================

enum ExtrudeBoundaryCondition
{
    NONE = 0, // 与其他线网格相邻的边界，只有step_suppression属性
    SPLAY,
    CONSTANT_X,
    CONSTANT_Y,
    CONSTANT_Z,
    FLOATING_X, // only suface
    FLOATING_Y, // only suface
    FLOATING_Z, // only suface
    Database_Constraint
};

enum StepMethod
{
    GEOMETRIC = 0,
    SUB_CONNECTOR
};

enum ExtrusionMethod
{
    HYPERBOLIC = 0,
    ALGEBRAIC
};

struct ExtrudeLineBoundaryCondition
{
    ExtrudeBoundaryCondition ebctype;
    double value;            // 边界条件附带的属性值（splay）
    double step_suppression; // 控制边界增长的速率（-1.0~1.0默认0.0，推测为控制该点的凹凸判断，因为将cornerfactor设为1.0时，step_suppression不在影响extrude）
};

struct PointBoundaryCondition {
    ExtrudeBoundaryCondition ebctype = SPLAY; // 每个点的边界条件类型，默认为SPLAY
    double value = 1.0;                       // 每个点对应的属性值 (例如splay值)
    // 如果需要，未来还可以添加更多逐点属性
};

struct ExtrudeSurfaceBoundaryCondition
{
    // double value; // 边界条件附带的属性值（splay）
    //ExtrudeBoundaryCondition ebctype;
    // [新增] 用于存储该边界上每个点的具体条件
    std::vector<PointBoundaryCondition> point_conditions;
    std::shared_ptr<TiGER::GeometrySurface> guide_surface; // 用于储存约束几何面

};

struct ExtrudeArgs
{
    StepMethod step_method = GEOMETRIC;
    // GEOMETRIC
    double current_height = 0.01;
    double growth_rate = 1.1;
    int step = 1;            // 增长层数
    double max_height = 0.0; // 为零表示不加限制
    double min_height = 0.0; // 为零表示不加限制
    // SUB_CONNECTOR
    std::vector<double> heights;

    // Stop condition totalheight在外部判断
    // jacobian criteria
    bool positive_skew = true;
    bool negative_skew = true;
    bool zero = true;
    bool negative = true;
    bool skewness = false;
    double skewness_value = 0.0;
    bool aspect_ratio = false;
    double aspect_ratio_value = 0.0;

    ExtrusionMethod ex_method = HYPERBOLIC;
};

// 最终优化的结构体
struct ExtrudeLineArgs : public ExtrudeArgs
{
    // 用于所有非曲面约束的拉伸模式
    std::array<double, 3> direction{ 1.0, 0.0, 0.0 };

    // 区分平面拉伸(true)或3D拉伸(false)
    // - true: 将 'direction' 视为平面法线
    // - false: 将 'direction' 视为拉伸方向 (Set Vector)
    bool is_plane = true;

    // <--- 新增开始
    // 用于控制拉伸方向的标志 (与 ExtrudeSurfaceArgs 保持一致)
    // - false = 默认方向 (向外/沿法线/沿 direction)
    // - true  = 相反方向 (向内/逆法线/逆 direction)
    bool extrude_inward = false;
    // <--- 新增结束

    // 约束几何
    std::shared_ptr<GeometrySurface> surface;

    double cornerfactor = 1.0;

    /**
     * @brief 面积平滑系数 (0.0 到 1.0)。
     * @details 控制单元目标面积分布的平滑程度，有助于生成更均匀的层厚。
     * 设为 0.0 表示禁用。
     */
    double area_smoothing_coeff = 0.0;

    /**
     * @brief 面积平滑的迭代次数。
     */
    int area_smoothing_iterations = 2;

    /**
     * @brief 隐式平滑系数 (通常为较小的值, 如 0.01 - 0.5)。
     * @details 在求解器内部对方程组施加一个四阶耗散项，有助于抑制高频振荡，提高数值稳定性。
     * 设为 0.0 表示禁用。
     */
    double implicit_smoothing_coeff = 0.0;

    /**
     * @brief 显式平滑系数 (0.0 到 1.0)。
     * @details 在计算出每层的位移向量后，对其进行拉普拉斯平滑，可以消除网格的局部锯齿。
     * 设为 0.0 表示禁用。
     */
    double explicit_smoothing_coeff = 0.0;

    /**
     * @brief 显式平滑的迭代次数。
     */
    int explicit_smoothing_iterations = 1;

    /**
     * @brief Kinsey-Barth/TVS (Total Variation Smoothing) 平滑系数。
     * @details 一种更高级的耗散方案，能够根据局部网格的压缩和拉伸情况自适应地施加平滑，
     * 在抑制振荡的同时能更好地保持网格的几何特征。
     * 设为 0.0 表示禁用。
     */
    double kinsey_barth_smoothing_coeff = 0.0;
};

struct ExtrudeSurfaceArgs : public ExtrudeArgs
{
    // Tolerances
    // smoothing 参数后定义

    // 新增：用于控制拉伸方向的标志
    // false = 向外拉伸 (默认)
    // true  = 向内拉伸
    bool extrude_inward = false;

    /**
     * @brief 体积平滑系数 (v_a)。对应 chap05.pdf 公式(5.13)。
     * @details 对每个推进层级的目标单元体积进行拉普拉斯平滑，使体积分布更均匀。
     * 推荐值: 0.0 到 0.5。设为 0.0 表示禁用。
     */
    double volume_smoothing_coeff = 0.0;
    int volume_smoothing_iterations = 2; // 体积平滑的迭代次数

    /**
     * @brief 显式平滑系数 (ε_e)。对应 chap05.pdf 公式(5.7) 右侧项。
     * @details 在求解器右端项(RHS)上添加一个二阶耗散项，用于平滑当前网格层的几何形状。
     * 数组元素 [0] 对应 ξ 方向 (i-index), [1] 对应 η 方向 (j-index)。
     * 推荐值: 0.0 到 0.5。设为 0.0 表示禁用。
     */
    std::array<double, 2> explicit_smoothing_coeffs = { 0.0, 0.0 };

    /**
     * @brief 隐式平滑系数 (ε_i)。对应 chap05.pdf 公式(5.7) 左侧项。
     * @details 在求解器左端项(LHS)上添加一个二阶耗散项，增强数值稳定性。
     * 数组元素 [0] 对应 ξ 方向 (i-index), [1] 对应 η 方向 (j-index)。
     * 论文建议 ε_i ≈ 2 * ε_e。推荐值: 0.0 到 1.0。设为 0.0 表示禁用。
     */
    std::array<double, 2> implicit_smoothing_coeffs = { 0.0, 0.0 };

    /**
     * @brief Kinsey-Barth 隐式因子 (θ)。对应 chap05.pdf 公式(5.7)。
     * @details 这是在横向 sweep 步骤中应用的隐式/耗散因子，可以有效抑制凹角区域的网格线交叉。
     * 数组元素 [0] 对应 ξ 方向 (i-index), [1] 对应 η 方向 (j-index)。
     * 推荐值: 0.0 到 4.0。 常用值为 1.0-2.0。
     */
    std::array<double, 2> kinsey_barth_factors = { 0.0, 0.0 };

    /**
     * @brief 是否启用尖锐外凸角点稳定性处理。
     * [cite_start]@details 对应参考文献 (8.2.3节)
     * 的尖角处理机制，可防止在尖点处网格推进过快导致质量下降。 [cite: 216]
     */
    bool apply_corner_stabilization = true;

    /**
     * @brief 触发角点稳定性处理的几何外角阈值（单位：度）。
     * [cite_start]@details 参考文献建议值为 240.0 度。 [cite: 227] 程序将处理内角小于 (360 - 阈值)
     * 的角点。
     */
    double corner_angle_threshold = 240.0;

};

/**
 * @brief 混合求解器所需的额外控制参数
 */
struct HybridExtrudeArgs {
    int hyperbolic_layers = 5;      // [控制] 使用双曲法生成的近壁面层数
    double total_thickness = 2.0;   // [控制] 网格拉伸的总厚度
    int total_layers = 20;          // [控制] 最终生成的总体网格层数
    int elliptic_iterations = 50;   // [控制] 椭圆求解器的迭代次数
};



    } // namespace Extrude
} // namespace TiGER