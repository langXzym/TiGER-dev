#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 计算单个四面体的体积
 * @param[in] coords 包含所有顶点坐标的数组，每个顶点是一个包含3个double的数组
 * @return double 返回计算得到的四面体体积
 */
Tiger_API double volume(const std::vector<std::array<double, 3>> &coords);

/**
 * @brief 直接通过四个顶点坐标计算四面体体积
 * @param[in] a 第一个顶点坐标
 * @param[in] b 第二个顶点坐标
 * @param[in] c 第三个顶点坐标
 * @param[in] d 第四个顶点坐标
 * @return double 返回计算得到的四面体体积
 * @note 这是最基本的体积计算公式实现
 */
Tiger_API double volume(const std::array<double, 3> &a,
                        const std::array<double, 3> &b,
                        const std::array<double, 3> &c,
                        const std::array<double, 3> &d);

/**
 * @brief 批量计算多个四面体的体积
 * @param[in] coords 包含所有顶点坐标的数组
 * @param[in] tetras 包含多个四面体索引的数组，每个元素是4个顶点索引
 * @param[out] vols 输出参数，存储计算得到的每个四面体体积
 * @note 输出向量vol会被清空并重新填充，大小将与tetras相同
 */
Tiger_API void volume(const std::vector<std::array<double, 3>> &coords,
                      const std::vector<std::array<int, 4>> &tetras,
                      std::vector<double> &vols);

/**
 * @brief 批量计算多个四面体的体积（变长索引版本）
 * @param[in] coords 包含所有顶点坐标的数组
 * @param[in] tetras 包含多个四面体索引的数组，每个元素是顶点索引的vector
 * @param[out] vols 输出参数，存储计算得到的每个四面体体积
 * @note 每个内部vector必须包含恰好4个索引，否则行为未定义
 */
Tiger_API void volume(const std::vector<std::array<double, 3>> &coords,
                      const std::vector<std::vector<int>> &tetras,
                      std::vector<double> &vols);

/**
 * @brief 计算体网格中所有四面体的体积
 * @param[in] volMesh 输入体网格数据
 * @param[out] vols 输出参数，存储计算得到四面体的体积
 */
Tiger_API void volume(const TiGER::VolumeMesh &volMesh, std::vector<double> &vols);

} // namespace TiGER