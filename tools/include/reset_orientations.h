#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

#include <Eigen/Dense>

namespace TiGER {

/**
 * @brief 重置网格面片方向并更新块标记
 * @param[in, out] mesh 需要更新绕向的面网格
 * @param[in] isOut 设置法向是否朝外
 * @note 标记数组将被更新在attribute_cell_int中
 * @warning 非流形边会被忽略但处理会继续执行
 */
Tiger_API void resetOrientations(TiGER::SurfaceMesh &mesh,
                                 bool keepAttr = true,
                                 bool isOut = false);

/**
 * @brief 重置网格面片方向并更新块标记
 * @param[in] pList 顶点坐标列表
 * @param[in, out] fList
 * 面片索引列表，如果为三角形四边形的混合网格，对于三角形列表的第四列将会被填充为-1
 * @param[out] marks 输出的面片所属块标记列表
 * @param[in] isOut 设置法向是否朝外
 * @warning 非流形边会被忽略但处理会继续执行
 */
Tiger_API void resetOrientations(const std::vector<std::vector<double>> &pList,
                                 std::vector<std::vector<int>> &fList,
                                 std::vector<int> &marks,
                                 bool isOut = false);

/**
 * @brief 重置网格面片方向并更新块标记
 * @param[in] pMat 顶点坐标矩阵
 * @param[in, out] fMat
 * 面片索引矩阵，传入时如果为三角形四边形混合矩阵，对于三角形的第四列应设为-1，否则会被当做四边形处理
 * @param[out] marks 输出的面片块标记向量
 * @param[in] isOut 设置法向是否朝外
 * @warning 非流形边会被忽略但处理会继续执行
 *
 */
Tiger_API void resetOrientations(const Eigen::MatrixXd &pMat,
                                 Eigen::MatrixXi &fMat,
                                 Eigen::VectorXi &marks,
                                 bool isOut = false);
}; // namespace TiGER
