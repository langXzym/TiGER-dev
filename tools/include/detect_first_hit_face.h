#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

#include <Eigen/Dense>

namespace TiGER {

/**
 * @brief 基于KD-Tree实现的检测每个三角形正反法线穿过的第一个三角形（即最近邻近三角形）
 * @param[in] surfMesh 需要加计算的三角形面网格
 * @param[out] markTris 穿过的第一个三角形
 * @param[out] dists 到第一个三角形的距离
 */
Tiger_API void detectFirstHitFace(const TiGER::SurfaceMesh &surfMesh,
                                  std::vector<int> &markTris,
                                  std::vector<double> &dists);

/**
 * @brief 基于KD-Tree实现的检测每个三角形正反法线穿过的第一个三角形（即最近邻近三角形）
 * @param[in] surfMesh 需要加计算的三角形面网格
 * @param[out] markTris 穿过的第一个三角形
 * @param[out] dists 到第一个三角形的距离
 * @param[out] FN 每个三角形的法线
 */
Tiger_API void detectFirstHitFace(const TiGER::SurfaceMesh &surfMesh,
                                  std::vector<int> &markTris,
                                  std::vector<double> &dists,
                                  Eigen::MatrixX3d &FN);

} // namespace TiGER
