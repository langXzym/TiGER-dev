#pragma once

#include "common/definitions.h"

#include <memory>
#include <numeric>
#include <string>
#include <vector>

// 指标声明
#define METRIC_DECLARE(NAME)             \
    std::pair<double, size_t> NAME##Min; \
    std::pair<double, size_t> NAME##Max; \
    double NAME##Avg{0.0};               \
    double NAME##Variance{0.0}

namespace TiGER {

enum class MetricType {
    TRI,
    QUAD,
    TETRA,
    PRISM,
    PYRAMID,
    HEX,
    MIXED
};

struct Metric {
    MetricType type;
    /**
     * @brief 将所有度量指标的统计结果导出到一个新的CSV文件中。
     * @param path 要创建的CSV文件的路径。
     * @param metrics 要导出质量评测结果。
     * @param precision 浮点数输出的精度。
     * @return 如果导出成功则返回 true，否则返回 false。
     */
    Tiger_API static bool exportToCSV(const std::string &path,
                                      const std::vector<std::unique_ptr<Metric>> &metrics,
                                      int precision = 8);

    /**
     * @brief 将所有度量指标的统计结果打印到标准输出。
     * @param precision 浮点数输出的精度（小数位数）。
     */
    virtual void print(int precision = 4) const = 0;

    /**
     * @brief 将所有度量指标的统计结果格式化为一个字符串。
     * @param precision 浮点数输出的精度（小数位数）。
     * @return 包含所有度量结果的格式化字符串。
     */
    virtual std::string string(int precision = 4) const = 0;

    /**
     * @brief 将所有度量指标的统计结果导出到一个新的CSV文件中。
     * @param path 要创建的CSV文件的路径。
     * @param precision 浮点数输出的精度。
     * @return 如果导出成功则返回 true，否则返回 false。
     */
    virtual bool exportToCSV(const std::string &path, int precision = 8) const = 0;

    /**
     * @brief 将所有度量指标的统计结果写入到一个已经打开的文件流中。
     * @param f 一个已经打开并准备好写入的 std::ofstream 文件输出流。
     * @param precision 浮点数输出的精度。
     * @return 如果写入成功则返回 true，否则返回 false。
     */
    virtual bool exportToCSV(std::ofstream &f, int precision = 8) const = 0;
};

/**
 * @struct TriMetric
 * @brief 存储和管理三角形网格质量度量结果的结构体。
 *
 * 该结构体继承自 Metric 基类，包含了一系列用于评估四边形单元质量的
 * 具体度量指标。每个指标都通过 METRIC_DECLARE
 * 宏进行声明，该宏封装了最小值、最大值、平均值和方差等统计信息。
 * 此外，该结构体还提供了将这些度量结果打印、格式化为字符串或导出到
 * CSV 文件的功能。
 */
enum class TriMetricType {
    AREA,
    ASPECT_RATIO,
    ASPECT_FROBENIUS,
    CONDITION,
    DISTORTION,
    EDGE_RATIO,
    EQUIANGLE_SKEW,
    MAXIMUM_ANGLE,
    MINIMUM_ANGLE,
    SCALED_JACOBIAN,
    RADIUS_RATIO,
    RELATIVE_SIZE_SQUARED,
    SHAPE,
    SHAPE_AND_SIZE,
    STRETCH,
};

struct TriMetric : public Metric {

    /// @brief 面积 (单元的有向面积)
    METRIC_DECLARE(area);

    /// @brief 纵横比 (最长边与最短高之比)
    METRIC_DECLARE(aspectRatio);

    /// @brief 弗罗贝尼乌斯纵横比 (基于雅可比矩阵的弗罗贝尼乌斯范数)
    METRIC_DECLARE(aspectFrobenius);

    /// @brief 条件数 (衡量单元相对于理想等边三角形的畸变程度)
    METRIC_DECLARE(condition);

    /// @brief 畸变度 (衡量从参数空间到物理空间的映射畸变程度)
    METRIC_DECLARE(distortion);

    /// @brief 边比 (单元中最长边与最短边之比)
    METRIC_DECLARE(edgeRatio);

    /// @brief 等角偏度
    /// (衡量单元角度相对于理想等边三角形的偏离程度，范围0-1，0表示理想等边，1表示退化)
    METRIC_DECLARE(equiangleSkew);

    /// @brief 最大角 (三角形三个内角中的最大值，单位：度)
    METRIC_DECLARE(maximumAngle);

    /// @brief 最小角 (三角形三个内角中的最小值，单位：度)
    METRIC_DECLARE(minimumAngle);

    /// @brief 缩放雅可比行列式 (标准化的雅可比行列式，理想等边单元值为1)
    METRIC_DECLARE(scaledJacobian);

    /// @brief 半径比 (外接圆半径与内切圆半径之比)
    METRIC_DECLARE(radiusRatio);

    /// @brief 相对尺寸平方 (单元面积与网格平均面积之比的平方，用于衡量尺寸均匀性)
    METRIC_DECLARE(relativeSizeSquared);

    /// @brief 形状度量 (一个综合性的度量，仅评估形状，忽略尺寸和朝向)
    METRIC_DECLARE(shape);

    /// @brief 形状与尺寸度量 (同时考虑形状和尺寸的综合度量)
    METRIC_DECLARE(shapeAndSize);

    /// @brief 拉伸度 (衡量单元在一个方向上的最大拉伸)
    METRIC_DECLARE(stretch);

    Tiger_API void print(int precision = 4) const override;
    Tiger_API std::string string(int precision = 4) const override;
    Tiger_API bool exportToCSV(const std::string &path, int precision = 8) const override;
    Tiger_API bool exportToCSV(std::ofstream &f, int precision = 8) const override;
};

/**
 * @struct QuadMetric
 * @brief 存储和管理四边形网格质量度量结果的结构体。
 *
 * 该结构体继承自 Metric 基类，包含了一系列用于评估四边形单元质量的
 * 具体度量指标。每个指标都通过 METRIC_DECLARE
 * 宏进行声明，该宏封装了最小值、最大值、平均值和方差等统计信息。
 * 此外，该结构体还提供了将这些度量结果打印、格式化为字符串或导出到
 * CSV 文件的功能。
 */

enum class QuadMetricType {
    AREA,
    ASPECT_RATIO,
    CONDITION,
    DISTORTION,
    EDGE_RATIO,
    JACOBIAN,
    MAX_ASPECT_FROBENIUS,
    MAXIMUM_ANGLE,
    MAX_EDGE_RATIO,
    MEAN_ASPECT_FROBENIUS,
    MINIMUM_ANGLE,
    ODDY,
    RADIUS_RATIO,
    RELATIVE_SIZE_SQUARED,
    SCALED_JACOBIAN,
    SHAPE,
    SHAPE_AND_SIZE,
    SHEAR,
    SHEAR_AND_SIZE,
    SKEW,
    STRETCH,
    TAPER,
    WARPAGE
};

struct QuadMetric : public Metric {

    /// @brief 面积 (单元的有向面积)
    METRIC_DECLARE(area);

    /// @brief 纵横比 (单元的最大拉伸程度)
    METRIC_DECLARE(aspectRatio);

    /// @brief 条件数 (衡量单元相对于理想正方形的畸变程度)
    METRIC_DECLARE(condition);

    /// @brief 畸变度 (衡量从参数空间到物理空间的映射畸变程度)
    METRIC_DECLARE(distortion);

    /// @brief 边比 (单元中最长边与最短边之比)
    METRIC_DECLARE(edgeRatio);

    /// @brief 雅可比行列式 (与有向面积成正比，反映单元的朝向和大小)
    METRIC_DECLARE(jacobian);

    /// @brief 最大弗罗贝尼乌斯纵横比 (在单元角点或中心计算的弗罗贝尼乌斯纵横比的最大值)
    METRIC_DECLARE(maxAspectFrobenius);

    /// @brief 最大角 (四边形四个内角中的最大值，单位：度)
    METRIC_DECLARE(maximumAngle);

    /// @brief 最大边比 (相邻边长之比的最大值)
    METRIC_DECLARE(maxEdgeRatio);

    /// @brief 平均弗罗贝尼乌斯纵横比 (在单元角点或中心计算的弗罗贝尼乌斯纵横比的平均值)
    METRIC_DECLARE(meanAspectFrobenius);

    /// @brief 最小角 (四边形四个内角中的最小值，单位：度)
    METRIC_DECLARE(minimumAngle);

    /// @brief Oddy度量 (衡量单元偏离平行四边形的程度)
    METRIC_DECLARE(oddy);

    /// @brief 半径比 (衡量单元的等尺寸程度)
    METRIC_DECLARE(radiusRatio);

    /// @brief 相对尺寸平方 (单元面积与网格平均面积之比的平方，用于衡量尺寸均匀性)
    METRIC_DECLARE(relativeSizeSquared);

    /// @brief 缩放雅可比行列式 (标准化的雅可比行列式，理想正方形值为1)
    METRIC_DECLARE(scaledJacobian);

    /// @brief 形状度量 (一个综合性的度量，仅评估形状，忽略尺寸和朝向)
    METRIC_DECLARE(shape);

    /// @brief 形状与尺寸度量 (同时考虑形状和尺寸的综合度量)
    METRIC_DECLARE(shapeAndSize);

    /// @brief 剪切度 (衡量单元的角扭曲程度，即偏离90度角的程度)
    METRIC_DECLARE(shear);

    /// @brief 剪切与尺寸度量 (同时考虑剪切和尺寸的综合度量)
    METRIC_DECLARE(shearAndSize);

    /// @brief 扭曲度/歪斜度 (衡量单元的非平面性或对角线之间的不正交性)
    METRIC_DECLARE(skew);

    /// @brief 拉伸度 (衡量单元在一个方向上的最大拉伸，通常与纵横比相关)
    METRIC_DECLARE(stretch);

    /// @brief 锥度 (衡量单元从一端到另一端的尺寸变化，即非平行性)
    METRIC_DECLARE(taper);

    /// @brief 翘曲度 (衡量四边形四个顶点偏离同一平面的程度)
    METRIC_DECLARE(warpage);

    void print(int precision = 4) const override;
    std::string string(int precision = 4) const override;
    bool exportToCSV(const std::string &path, int precision = 8) const override;
    bool exportToCSV(std::ofstream &f, int precision = 8) const override;
};

/**
 * @struct TetraMetric
 * @brief 存储和管理四面体网格质量度量结果的结构体。
 *
 * 该结构体继承自 Metric 基类，包含了一系列用于评估四边形单元质量的
 * 具体度量指标。每个指标都通过 METRIC_DECLARE
 * 宏进行声明，该宏封装了最小值、最大值、平均值和方差等统计信息。
 * 此外，该结构体还提供了将这些度量结果打印、格式化为字符串或导出到
 * CSV 文件的功能。
 */

enum class TetraMetricType {
    EDGE_RATIO,
    ASPECTBETA,
    ASPECT_DELTA,
    ASPECT_FROBENIUS,
    ASPECT_GAMMA,
    ASPECT_RATIO,
    COLLAPSE_RATIO,
    CONDITION,
    DISTORTION,
    EQUIANGLE_SKEW,
    EQUIVOLUME_SKEW,
    JACOBIAN,
    MINIMUM_ANGLE,
    RADIUS_RATIO,
    RELATIVE_SIZE_SQUARED,
    SCALED_JACOBIAN,
    SHAPE,
    SHAPE_AND_SIZE,
    VOLUME,
    ORTHOGONAL_QUALITY
};

struct TetraMetric : public Metric {
    /// @brief 边比 (单元中最长边与最短边之比)
    METRIC_DECLARE(edgeRatio);

    /// @brief 纵横比 Beta (基于体积和边长计算的纵横比度量)
    METRIC_DECLARE(aspectBeta);

    /// @brief 纵横比 Delta (与纵横比类似，通常指最长边与内切球半径之比)
    METRIC_DECLARE(aspectDelta);

    /// @brief 横纵比 Frobenius
    METRIC_DECLARE(aspectFrobenius);

    /// @brief 纵横比 Gamma (基于均方根边长与体积之比)
    METRIC_DECLARE(aspectGamma);

    /// @brief 纵横比 (最长边与内切球半径之比)
    METRIC_DECLARE(aspectRatio);

    /// @brief 坍塌比 (顶点到对面底面的高与底面最长边之比，用于检测"薄片"状退化单元)
    METRIC_DECLARE(collapseRatio);

    /// @brief 条件数 (衡量单元相对于理想等边四面体的畸变程度)
    METRIC_DECLARE(condition);

    /// @brief 畸变度 (衡量从参数空间到物理空间的映射畸变程度)
    METRIC_DECLARE(distortion);

    /// @brief 等角偏斜度（衡量角度偏离理想值的程度）
    METRIC_DECLARE(equiangleSkew);

    /// @brief 等体积偏斜度（衡量体积分布均匀性）
    METRIC_DECLARE(equivolumeSkew);

    /// @brief 雅可比行列式 (与有向体积成正比，反映单元的朝向和大小)
    METRIC_DECLARE(jacobian);

    /// @brief 最小二面角 (四面体六个二面角中的最小值，单位：度)
    METRIC_DECLARE(minimumAngle);

    /// @brief 半径比 (外接球半径与内切球半径之比)
    METRIC_DECLARE(radiusRatio);

    /// @brief 相对尺寸平方 (单元体积与网格平均体积之比的平方，用于衡量尺寸均匀性)
    METRIC_DECLARE(relativeSizeSquared);

    /// @brief 缩放雅可比行列式 (标准化的雅可比行列式，理想等边单元值为1)
    METRIC_DECLARE(scaledJacobian);

    /// @brief 形状度量 (一个综合性的度量，仅评估形状，忽略尺寸和朝向)
    METRIC_DECLARE(shape);

    /// @brief 形状与尺寸度量 (同时考虑形状和尺寸的综合度量)
    METRIC_DECLARE(shapeAndSize);

    /// @brief 体积 (单元的有向体积)
    METRIC_DECLARE(volume);

    /// @brief 正交质量 (衡量四面体单元的正交性)
    METRIC_DECLARE(orthogonal);

    void print(int precision = 4) const override;
    std::string string(int precision = 4) const override;
    bool exportToCSV(const std::string &path, int precision = 8) const override;
    bool exportToCSV(std::ofstream &f, int precision = 8) const override;
};

/**
 * @struct PrismMetric
 * @brief 存储和管理三棱柱（Prism）网格质量度量结果的结构体
 *
 * 该结构体继承自 Metric 基类，包含了一系列用于评估三棱柱单元质量的
 * 具体度量指标。每个指标都通过 METRIC_DECLARE
 * 宏进行声明，该宏封装了最小值、最大值、平均值和方差等统计信息。
 * 此外，该结构体还提供了将这些度量结果打印、格式化为字符串或导出到
 * CSV 文件的功能。
 */

enum class PrismMetricType {
    CONDITION,
    DISTORTION,
    EDGE_RATIO,
    EQUIANGLE_SKEW,
    JACOBIAN,
    MAX_ASPECT_FROBENIUS,
    MAX_STRETCH,
    MEAN_ASPECT_FROBENIUS,
    SCALED_JACOBIAN,
    SHAPE,
    VOLUME,
    ORTHOGONAL_QUALITY
};

struct PrismMetric : public Metric {

    /// @brief 条件数 (衡量单元相对于理想三棱柱的畸变程度，数值越小表示质量越好)
    METRIC_DECLARE(condition);

    /// @brief 畸变度 (衡量从参数空间到物理空间的映射畸变程度，反映单元形状的保真度)
    METRIC_DECLARE(distortion);

    /// @brief 边比 (单元中最长边与最短边之比，反映边长的均匀性)
    METRIC_DECLARE(edgeRatio);

    /// @brief 等角偏斜度 (衡量单元角度相对于理想角度的偏差，0表示完美，1表示最差)
    METRIC_DECLARE(equiangleSkew);

    /// @brief 雅可比行列式 (与有向体积成正比，反映单元的朝向和大小，正值表示有效单元)
    METRIC_DECLARE(jacobian);

    /// @brief 最大Frobenius纵横比 (单元各面中最大的Frobenius纵横比，反映最差的面质量)
    METRIC_DECLARE(maxAspectFrobenius);

    /// @brief 最大拉伸比 (单元在各个方向上的最大拉伸程度)
    METRIC_DECLARE(maxStretch);

    /// @brief 平均Frobenius纵横比 (单元所有面Frobenius纵横比的平均值)
    METRIC_DECLARE(meanAspectFrobenius);

    /// @brief 缩放雅可比行列式 (标准化的雅可比行列式，理想单元值为1)
    METRIC_DECLARE(scaledJacobian);

    /// @brief 形状度量 (一个综合性的度量，仅评估形状质量，忽略尺寸和朝向)
    METRIC_DECLARE(shape);

    /// @brief 体积 (单元的有向体积，反映单元的大小)
    METRIC_DECLARE(volume);

    /// @brief 正交质量 (衡量三棱柱单元的正交性)
    METRIC_DECLARE(orthogonal);

    void print(int precision = 4) const override;
    std::string string(int precision = 4) const override;
    bool exportToCSV(const std::string &path, int precision = 8) const override;
    bool exportToCSV(std::ofstream &f, int precision = 8) const override;
};

enum class PyramidMetricType {
    VOLUME,
    SCALED_JACOBIAN,
    SHAPE,
    EQUIANGLE_SKEW,
    JACOBIAN,
    ORTHOGONAL_QUALITY
};

struct PyramidMetric : public Metric {
    /// @brief 体积 (单元的有向体积)
    METRIC_DECLARE(volume);

    /// @brief 缩放雅可比行列式 (标准化的雅可比行列式，理想单元值为1)
    METRIC_DECLARE(scaledJacobian);

    /// @brief 形状度量 (一个综合性的度量，仅评估形状质量，忽略尺寸和朝向)
    METRIC_DECLARE(shape);

    /// @brief 等角偏斜度 (衡量单元角度相对于理想角度的偏差，0表示完美，1表示最差)
    METRIC_DECLARE(equiangleSkew);

    /// @brief 雅可比行列式 (与有向体积成正比，反映单元的朝向和大小，正值表示有效单元)
    METRIC_DECLARE(jacobian);

    /// @brief 正交质量 (衡量金字塔单元的正交性)
    METRIC_DECLARE(orthogonal);

    void print(int precision = 4) const override;
    std::string string(int precision = 4) const override;
    bool exportToCSV(const std::string &path, int precision = 8) const override;
    bool exportToCSV(std::ofstream &f, int precision = 8) const override;
};

enum class VolumeMetricType {
    VOLUME,
    EQUIANGLE_SKEW,
    ORTHOGONAL_QUALITY,
    EQUIVOLUME_SKEW,
    COMPONENT_VOLUME,
    SKEWNESS,
    MAX_ANGLE,
    MIN_ANGLE,
    NON_ORTHOGONAL,
    ASPECT_RATIO,
    MIN_WARPAGE,
    MAX_WARPAGE
};

struct VolumeMetric : public Metric {
    /// @brief 体积 (单元的有向体积)
    METRIC_DECLARE(volume);

    /// @brief 等角偏斜度 (衡量单元角度相对于理想角度的偏差，0表示完美，1表示最差)
    METRIC_DECLARE(equiangleSkew);

    /// @brief 正交质量 (衡量单元的正交性)
    METRIC_DECLARE(orthogonal);

    /// @brief 体积偏斜度 (衡量单元体积分布的均匀性，0表示完美，1表示最差)
    METRIC_DECLARE(equivolumeSkew);

    /// @brief 局部最小体积 (切割单元为四面体取最小体积，检测局部塌陷和翻转)
    METRIC_DECLARE(componentVolume);

    /// @brief 偏斜度 (衡量单元的偏斜程度，0表示完美，1表示最差)
    METRIC_DECLARE(skewness);

    /// @brief 最大角 (单元内所有角度中的最大值，单位：度)
    METRIC_DECLARE(maxAngle);

    /// @brief 最小角 (单元内所有角度中的最小值，单位：度)
    METRIC_DECLARE(minAngle);

    /// @brief 最大非正交角度 (单元面与理想正交面的最大偏离角度，单位：度)
    METRIC_DECLARE(nonOrthogonal);

    /// @brief 纵横比 (单元的纵横比，衡量其形状质量)
    METRIC_DECLARE(aspectRatio);

    /// @brief 最小翘曲度 (衡量单元的非平面性或对角线之间的不正交性)
    METRIC_DECLARE(minWarpage);

    /// @brief 最大翘曲度 (衡量单元的非平面性或对角线之间的不正交性)
    METRIC_DECLARE(maxWarpage);

    void print(int precision = 4) const override;
    std::string string(int precision = 4) const override;
    bool exportToCSV(const std::string &path, int precision = 8) const override;
    bool exportToCSV(std::ofstream &f, int precision = 8) const override;
};
} // namespace TiGER
