#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "common/discrete_geometry_struct.h"

#include <Eigen/Dense>
#include <functional>

namespace TiGER {

enum IntersectionResult {
    // line-line
    DISJOINT = 0,  // 完全分离
    SHAREVERTEX,  // 共享顶点
    SHAREEDGE,    // 共享边
    INTERSECT,    // 相交于非顶点/边位置
    // line-tri
    LTI_INTERSECT_NOD,      // 相交于三角形顶点
    LTI_INTERSECT_EDG,      // 相交于三角形边
    LTI_INTERSECT_FAC,      // 相交于三角形内
    LTI_INTERSECT_INS,      // 线段完全在三角形内部
    // Special cases
    LTI_INTERSECT_EDG_FACE, // 一个端点在面内，一个在边上
    LTI_INTERSECT_NOD_EDG,  // 一个端点是顶点，另一个在边上
    LTI_INTERSECT_EDG_EDG, // 两端点都在边上
    // point-tri
    NOD_INTERSECT_NOD, // 点在顶点上
    NOD_INTERSECT_EDG, // 点在边上
    NOD_INTERSECT_FAC // 点在面内
};


/**
 * @brief 点-线段的投影点&距离
 *
 * @param[in] p 点
 * @param[in] a 线段端点
 * @param[in] b 线段端点
 * @param[out] projectPoint 投影点
 * @param[out] pointToSegmentDistance 距离
 *
 */
Tiger_API void projectPointToSegment(const Eigen::RowVector3d &p,
                                     const Eigen::RowVector3d &a,
                                     const Eigen::RowVector3d &b,
                                     Eigen::RowVector3d &projectPoint,
                                     double &pointToSegmentDistance);

/**
 * @brief 点-三角形的投影点&距离
 *
 * @param[in] p 点
 * @param[in] a 三角形端点
 * @param[in] b 三角形端点
 * @param[in] c 三角形端点
 * @param[out] projectPoint  投影点
 * @param[out] pointToTriDistance 距离
 *
 */
Tiger_API void projectPointToTriangle(const Eigen::RowVector3d &p,
                                      const Eigen::RowVector3d &a,
                                      const Eigen::RowVector3d &b,
                                      const Eigen::RowVector3d &c,
                                      Eigen::RowVector3d &projectPoint,
                                      double &pointToTriDistance);

/**
 * @brief 线-单个三角形的投影
 *
 * @param[in] e1 线段端点
 * @param[in] e2 线段端点
 * @param[in] a 三角形端点
 * @param[in] b 三角形端点
 * @param[in] c 三角形端点
 * @param[out] projectEdge  投影边  可能没有
 *
 */
Tiger_API void projectSegmentOntoTriangle(const Eigen::RowVector3d &e1,
                                          const Eigen::RowVector3d &e2,
                                          const Eigen::RowVector3d &a,
                                          const Eigen::RowVector3d &b,
                                          const Eigen::RowVector3d &c,
                                          std::vector<Eigen::RowVector3d> &projectEdge);

/**
 * @brief 线线投影
 *
 * @param[in] a 线段端点
 * @param[in] b 线段端点
 * @param[in] c 线段端点
 * @param[in] d 线段端点
 * @param[out] closestPoint1  ab上的投影点
 * @param[out] closestPoint2  cd上的投影点
 *
 */
Tiger_API double projectSegmentOntoSegment(const Eigen::RowVector3d &a,
                                           const Eigen::RowVector3d &b,
                                           const Eigen::RowVector3d &c,
                                           const Eigen::RowVector3d &d,
                                           Eigen::RowVector3d &closestPoint1,
                                           Eigen::RowVector3d &closestPoint2); // 投影点

/**
 * @brief 线-曲面投影
 *
 * @param[in] e1 线段端点
 * @param[in] e2 线段端点
 * @param[in] surfIn 指定是否为投影面
 * @param[in] eps r容差
 * @param[out] proPoints  投影点
 * @param[out] proPointIndex 交点所在边
 * @note 如果是在三角形内部 [-1, tri_id]；在边上 [p1,p2]
 */
Tiger_API void projectSegmentOntoSurface(const Eigen::RowVector3d &e1,
                                         const Eigen::RowVector3d &e2,
                                         const SurfaceMesh &surfIn,
                                         const double &eps,
                                         std::vector<Eigen::RowVector3d> &proPoints,
                                         std::vector<std::array<int, 2>> &proPointIndex);

/**
 * @brief 边插点
 *
 * @param[in] surfIn 输入网格
 * @param[in] edgeIn 对应边
 * @param[in] points 插入点序列 （包括原本线段端点）
 * @param[out] surfOut  输出网格
 *
 */
Tiger_API void repairEdge(const SurfaceMesh &surfIn,
                          const std::array<int, 2> &edgeIn,
                          const std::vector<Eigen::RowVector3d> &points,
                          SurfaceMesh &surfOut);

/**
 * @brief 三角片内部插点
 *
 * @param[in] surfIn 输入网格
 * @param[in] triId 插入的三角形ID
 * @param[in] point 插入点
 * @param[out] surfOut  输出网格
 *
 */
Tiger_API void repairTriangle(const SurfaceMesh &surfIn,
                              const DiscreteGeometry::TriangleIndex &triId,
                              const Eigen::RowVector3d &point,
                              SurfaceMesh &surfOut);

/**
 * @brief 线分割三角形
 *
 * @param[in] a 三角形端点
 * @param[in] b 三角形端点
 * @param[in] c 三角形端点
 * @param[in] projectPoins 端点
 * @param[in] vertextid 默认[-1，-1]  线段端点在 三角形端点
 * @param[in] edgeid 默认[-1，-1] 线段端点在边上
 * @param[out] surfOut  分割结果
 *
 */
Tiger_API void partition(const Eigen::RowVector3d &a,
                         const Eigen::RowVector3d &b,
                         const Eigen::RowVector3d &c,
                         const std::vector<Eigen::RowVector3d> &projectPoins,
                         const std::array<int, 2> &vertextid,
                         const std::array<int, 2> &edgeid,
                         TiGER::SurfaceMesh &surfOut);

/**
 * @brief 检测3d线线相交
 *
 * @param[in] e1 线段1端点
 * @param[in] e2 线段1端点
 * @param[in] e3 线段2端点
 * @param[in] e4 线段2端点
 * @param[out] intersectionPoints 交点
 *
 * @return IntersectionResult 相交类型
 */
Tiger_API IntersectionResult intersectLines(const Eigen::RowVector3d &e1,
                                            const Eigen::RowVector3d &e2,
                                            const Eigen::RowVector3d &e3,
                                            const Eigen::RowVector3d &e4,
                                            std::vector<Eigen::RowVector3d> &intersectionPoints);

/**
 * @brief 检测2d线线相交
 *
 * @param[in] e1 线段1端点
 * @param[in] e2 线段1端点
 * @param[in] e3 线段2端点
 * @param[in] e4 线段2端点
 * @param[out] intersectionPoints 交点
 *
 * @return IntersectionResult 相交类型
 */
Tiger_API IntersectionResult intersectLines2D(const Eigen::Vector2d &e1,
                                              const Eigen::Vector2d &e2,
                                              const Eigen::Vector2d &e3,
                                              const Eigen::Vector2d &e4,
                                              std::vector<Eigen::Vector2d> &intersectionPoints);

/**
 * @brief 计算线段与三角形的精确相交情况
 * @param[in] e1 线段起点坐标
 * @param[in] e2 线段终点坐标
 * @param[in] a 三角形第一个顶点坐标
 * @param[in] b 三角形第二个顶点坐标
 * @param[in] c 三角形第三个顶点坐标
 * @param[out] intersectionPoints 存储所有相交点的容器
 * @return IntersectionResult 相交类型枚举值
 * @note
 * 算法说明：
 * 1. 使用精确几何计算避免浮点误差
 * 2. 处理5种相交情况：
 *    （1）线段在平面同侧
 *    （2）起点在平面上
 *    （3）终点在平面上
 *    （4）线段完全在平面上
 *    （5）线段与平面相交
 * 3. 支持返回顶点、边、面三种相交类型
 *
 * @warning
 * 1. 需要预先调用exactinit_threadSafe()初始化精确计算环境
 * 2. 三角形顶点必须按顺序给出
 * 3. 退化三角形会导致计算错误
 */
Tiger_API IntersectionResult
intersectLineWithTriangle(const Eigen::RowVector3d &e1,
                          const Eigen::RowVector3d &e2,
                          const Eigen::RowVector3d &a,
                          const Eigen::RowVector3d &b,
                          const Eigen::RowVector3d &c,
                          std::vector<Eigen::RowVector3d> &intersectionPoints);
/**
 * @brief 计算二维空间中线段与三角形的精确相交情况
 * @param[in] e1 线段起点坐标
 * @param[in] e2 线段终点坐标
 * @param[in] a 三角形第一个顶点坐标
 * @param[in] b 三角形第二个顶点坐标
 * @param[in] c 三角形第三个顶点坐标
 * @param[out] intersectionPoints 存储所有相交点的容器
 * @return IntersectionResult 相交类型枚举值
 *
 * @note
 * 算法说明：
 * 1. 使用精确几何计算(Orientation Test)判断相对位置关系
 * 2. 处理多种相交情况：
 *    （1）线段完全在三角形内部
 *    （2）一个端点在三角形内部/边界
 *    （3）两个端点都在外部
 * 3. 支持返回7种相交类型：
 *    （1）包含在内部(LTI_INTERSECT_INS)
 *    （2）顶点相交(LTI_INTERSECT_NOD)
 *    （3）边相交(LTI_INTERSECT_EDG)
 *    （4）顶点+边相交(LTI_INTERSECT_NOD_EDG)
 *    （5）无相交(DISJOINT)
 *
 * @warning
 * 1. 需要保证三角形顶点按顺序给出(顺时针或逆时针)
 * 2. 退化三角形(三点共线)会导致计算错误
 * 3. 使用1e-10作为浮点误差阈值
 */
Tiger_API IntersectionResult
intersectLineWithTriangle2D(const Eigen::Vector2d &e1,
                            const Eigen::Vector2d &e2,
                            const Eigen::Vector2d &a,
                            const Eigen::Vector2d &b,
                            const Eigen::Vector2d &c,
                            std::vector<Eigen::Vector2d> &intersectionPoints);
/**
 * @brief 判断三维点与三角形的空间位置关系
 * @param[in] point 待判断的点坐标
 * @param[in] triA 三角形第一个顶点坐标
 * @param[in] triB 三角形第二个顶点坐标
 * @param[in] triC 三角形第三个顶点坐标
 * @return IntersectionResult 相交类型枚举值
 *
 * @warning
 * 1. 三角形顶点必须按顺序给出(顺时针或逆时针)
 * 2. 退化三角形(三点共线)会导致计算错误
 * 3. 使用浮点误差阈值1e-10进行零值判断
 * 4. 要求预先初始化精确计算环境(exactinit_threadSafe)
 */
Tiger_API IntersectionResult intersectPointWithTriangle(const Eigen::RowVector3d &p,
                                                        const Eigen::RowVector3d &a,
                                                        const Eigen::RowVector3d &b,
                                                        const Eigen::RowVector3d &c);

} // namespace TiGER
