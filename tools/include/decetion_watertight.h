#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 水密性检测，返回是否水密
 * @param[in] surfMesh 待检测是面网格
 * @param[out] edges 返回存在的非流行边
 * @return bool 返回是否水密
 */
Tiger_API bool decetionWatertight(const TiGER::SurfaceMesh &surfMesh,
                                  std::vector<std::vector<int>> &edges);
/**
 * @brief 检查网格是否水密
 * 
 * @param[in] mesh 输入为 SurfaceMesh
 * @param[in] checj_euler 是否检查欧拉示性数（拓扑等价球）
 * @return true/false 水密/存在边界边、非流形边或非流形顶点、或者欧拉示性数不为 2x非联通网格个数（可以选）
 * @author XuJianqi(solaxjq@163.com)
 * @date 2025-06-10
 */
Tiger_API bool decetionWatertight(const TiGER::SurfaceMesh &mesh, bool checkEuler = false);

} // namespace TiGER
