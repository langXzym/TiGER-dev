#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 三角形网格细分算法（Loop细分）
 * @param[in] input 输入表面网格
 * @param[out] output 输出细分后的网格
 * @param[in] subdivisionTimes 细分次数
 */
Tiger_API void subdivideGrid(const TiGER::SurfaceMesh &input,
                             TiGER::SurfaceMesh &output,
                             int subdivisionTimes);

} // namespace TiGER
// 细分三角形网格
