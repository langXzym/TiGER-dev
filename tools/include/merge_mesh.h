#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "mesh_algorithm_parameters.h"

namespace TiGER {

/**
 * @brief 合并多个线面网格到目标网格
 * @param[in] input 输入线网格集合
 * @param[out] output 合并后的线网格
 * @param[in] inheritAttributes 是否继承输入网格属性（默认false）
 * @param[in] eps 合并点去重的容差
 */
Tiger_API void mergeMesh(const std::vector<TiGER::LineMesh> &input,
                         TiGER::LineMesh &output,
                         double eps = 1e-4,
                         bool inheritAttributes = false);

/**
 * @brief 合并多个表面网格到目标网格
 * @param[in] input 输入面网格集合
 * @param[out] output 合并后的面网格
 * @param[in] inheritAttributes 是否继承输入网格属性（默认false）
 * @param[in] eps 合并点去重的容差
 */
Tiger_API void mergeMesh(const std::vector<TiGER::SurfaceMesh> &input,
                         TiGER::SurfaceMesh &output,
                         double eps = 1e-4,
                         bool inheritAttributes = false);

/**
 * @brief 合并多个体面网格、表面网格到目标网格
 * @param[in] input 输入体网格集合
 * @param[out] output 合并后的体面网格
 * @param[in] inheritAttributes 是否继承输入网格属性（默认false）
 * @param[in] eps 合并点去重的容差
 */
Tiger_API void mergeMesh(const std::vector<TiGER::VolumeMesh> &input,
                         TiGER::VolumeMesh &output,
                         double eps = 1e-4,
                         bool inheritAttributes = false);

} // namespace TiGER
