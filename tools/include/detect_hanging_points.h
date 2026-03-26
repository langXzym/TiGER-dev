#pragma once

#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 检测悬挂点
 * @param[in] mesh 需要检测的面网格
 * @param[in] eps 检测阈值
 * @param[out] isHanging 返回当前点是否为悬挂点
 * @return int 悬挂点的个数
 */ 
Tiger_API int detectHangingPoints(const TiGER::SurfaceMesh &surfMesh,
                                  double eps,
                                  std::vector<bool> &isHanging);

} // namespace TiGER
