#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 检测并标记不良三角形面片
 * @param[in] mesh 表面网格
 * @param[out] marks 标记当前是否为不良面片
 * @param[in] degree 最小允许角度阈值(度)
 * @warning ⻆度计算使⽤点积⽅法，可能对退化三⻆形不准确.
 */
Tiger_API void detectBadFacets(const TiGER::SurfaceMesh &mesh,
                               std::vector<bool> &marks,
                               double degree);
} // namespace TiGER
