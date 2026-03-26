#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {
/**
 * @brief 通过扫掠表面网格生成棱柱体体积网格,
 * 该函数将三角表面网格沿法线方向按指定高度进行多层扫掠，生成三维棱柱体体积网格
 *
 * @param[in] input 输入表面网格（三角网格）
 * @param[out] output 输出的体积网格（棱柱单元）
 * @param[in] heights 各层扫掠高度值数组
 */
Tiger_API void sweptPrism(const TiGER::SurfaceMesh &input,
                          TiGER::VolumeMesh &output,
                          const std::vector<double> &heights);
/**
 * @brief 将体网格中的三棱柱切割成四面体
 *
 * @param[in] input 输入的含有三棱柱的体网格
 * @param[out] output 输入的仅含有四面体的体网格
 */
Tiger_API void prismToTetra(const TiGER::VolumeMesh &input, TiGER::VolumeMesh &output);
} // namespace TiGER
