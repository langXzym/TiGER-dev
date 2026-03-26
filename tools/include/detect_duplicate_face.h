#pragma once

#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 检测重复面
 * @param[in] mesh 需要检测的面网格
 * @param[out] pre 返回与当前面相同面的下标，没有则为-1
 * @return int 重复面的个数
 */ 
Tiger_API int detectDuplicateFace(const TiGER::SurfaceMesh &mesh, std::vector<int> &pre);

} // namespace TiGER