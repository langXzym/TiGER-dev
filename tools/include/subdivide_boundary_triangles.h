#pragma once

#include "common/definitions.h"

#include <Eigen/Dense>

namespace TiGER {

/**
 * @brief 划分处于边界上的三角形
 * @param[in, out] V 点
 * @param[in, out] F 面
 * @param[in, out] M 属性
 */
Tiger_API void subdivideBoundaryTriangles(Eigen::MatrixXd &V,
                                          Eigen::MatrixXi &F,
                                          Eigen::MatrixXi &M);

} // namespace TiGER
