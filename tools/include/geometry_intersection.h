#pragma once

#include "common/definitions.h"

#include <Eigen/Dense>

namespace TiGER {
/**
 * @brief 计算三点在2D平面中的方向（有向面积）
 * @param[in] pi 第一个点坐标
 * @param[in] pj 第二个点坐标
 * @param[in] pk 第三个点坐标
 * @return double 有向面积值（叉积结果）
 * @note
 * 返回值含义：
 * 1. >0: 三点呈逆时针方向排列
 * 2. <0: 三点呈顺时针方向排列
 * 3. =0: 三点共线
 */
Tiger_API double direction(const Eigen::Vector2d &pi,
                           const Eigen::Vector2d &pj,
                           const Eigen::Vector2d &pk);

/**
 * @brief 计算三点形成的夹角的正弦值
 * @param[in] pi 夹角顶点坐标
 * @param[in] pj 第一个边端点坐标
 * @param[in] pk 第二个边端点坐标
 * @return double 夹角的正弦值（范围[-1,1]）
 * @note 结果已归⼀化，可直接表⽰夹⻆的正弦，计算前会自动对向量进行归一化处理
 *
 */
Tiger_API double angleSin(const Eigen::Vector2d &pi,
                          const Eigen::Vector2d &pj,
                          const Eigen::Vector2d &pk);

/**
 * @brief 计算三点形成的夹角度数
 * @param[in] a 第一个点坐标
 * @param[in] b 夹角顶点坐标
 * @param[in] c 第三个点坐标
 * @return double 夹角度数(0-180度)
 * @note
 * 1.结果总是返回正值(0-180度)
 * 2.自动处理浮点计算误差
 * 3.适用于3D空间中的角度计算
 * 4.如果输入点重合，返回0度
 */
Tiger_API double angleDegree(const Eigen::RowVector3d &a,
                             const Eigen::RowVector3d &b,
                             const Eigen::RowVector3d &c);

/**
 * @brief 判断点 pk 是否位于线段 pi-pj 上（不包括端点）
 * @param[in] pi 线段起点坐标
 * @param[in] pj 线段终点坐标
 * @param[in] pk 待检测点坐标
 * @return bool 点 pk 是否在线段 pi-pj 上（不包括端点）
 * @warning 此函数不检查点 pk 是否与线段共线，仅检查坐标范围。使用 1e-10 作为距离容差判断点重合.如需包含端点检测，需要修改条件。通常与 direction() 函数配合使用实现完整点在线段上的判断
 *
 */
Tiger_API bool onSegment(const Eigen::Vector2d &pi,
                         const Eigen::Vector2d &pj,
                         const Eigen::Vector2d &pk);

/**
 * @brief 判断点是否在三角形内（包括边界）
 * @param[in] point 待检测的点坐标
 * @param[in] triA 三角形顶点A坐标
 * @param[in] triB 三角形顶点B坐标
 * @param[in] triC 三角形顶点C坐标
 * @return bool 点是否在三角形内或边界上
 */
Tiger_API bool isPointInTriangle(const Eigen::RowVector3d &point,
                                 const Eigen::RowVector3d &triA,
                                 const Eigen::RowVector3d &triB,
                                 const Eigen::RowVector3d &triC);

/**
 * @brief 检查两条线段是否相交
 * @param[in] line1Start 第一条线段的起点坐标
 * @param[in] line1End 第一条线段的终点坐标
 * @param[in] line2Start 第二条线段的起点坐标
 * @param[in] line2End 第二条线段的终点坐标
 * @return bool 两条线段是否相交
 */
Tiger_API bool checkIntersection(const Eigen::Vector2d &line1Start,
                                 const Eigen::Vector2d &line1End,
                                 const Eigen::Vector2d &line2Start,
                                 const Eigen::Vector2d &line2End);

/**
 * @brief 判断2D线段与三角形是否相交
 * @param[in] lineStart 线段起点坐标
 * @param[in] lineEnd 线段终点坐标
 * @param[in] triA 三角形顶点A坐标
 * @param[in] triB 三角形顶点B坐标
 * @param[in] triC 三角形顶点C坐标
 * @return bool 是否相交
 */
bool lineTri2DIntersection(const Eigen::Vector2d &lineStart,
                           const Eigen::Vector2d &lineEnd,
                           const Eigen::Vector2d &triA,
                           const Eigen::Vector2d &triB,
                           const Eigen::Vector2d &triC);

/**
 * @brief 判断线段与三角形是否相交
 * @param[in] lineStart 线段起点坐标
 * @param[in] lineEnd 线段终点坐标
 * @param[in] triA 三角形顶点A坐标
 * @param[in] triB 三角形顶点B坐标
 * @param[in] triC 三角形顶点C坐标
 * @param[in] distStart 线段起点到三角形平面的距离
 * @param[in] distEnd 线段终点到三角形平面的距离
 * @return bool 是否相交
 */
Tiger_API bool lineTriIntersection(const Eigen::RowVector3d &lineStart,
                                   const Eigen::RowVector3d &lineEnd,
                                   const Eigen::RowVector3d &triA,
                                   const Eigen::RowVector3d &triB,
                                   const Eigen::RowVector3d &triC,
                                   double distStart,
                                   double distEnd);
/**
 * @brief 判断3D线段与三角形是否相交
 * @param[in] lineStart 线段起点坐标
 * @param[in] lineEnd 线段终点坐标
 * @param[in] triA 三角形顶点A坐标
 * @param[in] triB 三角形顶点B坐标
 * @param[in] triC 三角形顶点C坐标
 * @return bool 是否相交
 */
Tiger_API bool lineTriIntersection(const Eigen::RowVector3d &lineStart,
                                   const Eigen::RowVector3d &lineEnd,
                                   const Eigen::RowVector3d &triA,
                                   const Eigen::RowVector3d &triB,
                                   const Eigen::RowVector3d &triC);

/**
 * @brief 判断两个三角形是否相交
 * @param[in] triangles 包含两个三角形顶点坐标的数组
 * @return bool 两个三角形是否相交
 */
Tiger_API bool triTriIntersection(const std::array<Eigen::RowVector3d, 6> &triangles);

/**
 * @brief 判断两个三角形是否相交
 * @param[in] tri1 第一个三角形的三个顶点坐标数组
 * @param[in] tri2 第二个三角形的三个顶点坐标数组
 * @return bool 两个三角形是否相交
 *
 */
Tiger_API bool triTriIntersection(const std::array<Eigen::RowVector3d, 3> &tri1,
                                  const std::array<Eigen::RowVector3d, 3> &tri2);
/**
 * @brief 判断两个三角形是否相交（矩阵输入版本）
 * @param[in] tri1Matrix 第一个三角形的顶点坐标矩阵(3x3)
 * @param[in] tri2Matrix 第二个三角形的顶点坐标矩阵(3x3)
 * @return bool 两个三角形是否相交
 *
 */
Tiger_API bool triTriIntersection(const Eigen::MatrixX3d &tri1Matrix,
                                  const Eigen::MatrixX3d &tri2Matrix);

/**
 * @brief 判断两个三角形是否相交（精确几何计算版本）
 * @param[in] tri1A 第一个三角形的顶点A坐标
 * @param[in] tri1B 第一个三角形的顶点B坐标
 * @param[in] tri1C 第一个三角形的顶点C坐标
 * @param[in] tri2A 第二个三角形的顶点A坐标
 * @param[in] tri2B 第二个三角形的顶点B坐标
 * @param[in] tri2C 第二个三角形的顶点C坐标
 * @return bool 两个三角形是否相交
 * @note
 * 1.使用精确几何计算(orient3d)避免浮点误差
 * 2.处理所有可能的相交情况，包括共面情况
 * 3.依赖lineTriIntersection函数进行边-三角形相交测试
 * 4.性能较高，适用于精确碰撞检测
 */
Tiger_API bool triTriIntersection(const Eigen::RowVector3d &tri1A,
                                  const Eigen::RowVector3d &tri1B,
                                  const Eigen::RowVector3d &tri1C,
                                  const Eigen::RowVector3d &tri2A,
                                  const Eigen::RowVector3d &tri2B,
                                  const Eigen::RowVector3d &tri2C);

/**
 * @brief 判断线段与三角形是否相交（带几何容差处理）
 * @param[in] lineStart 线段起点坐标
 * @param[in] lineEnd 线段终点坐标
 * @param[in] triA 三角形顶点A坐标
 * @param[in] triB 三角形顶点B坐标
 * @param[in] triC 三角形顶点C坐标
 * @param[in] distStart 线段起点到三角形平面的有向距离
 * @param[in] distEnd 线段终点到三角形平面的有向距离
 * @return bool 线段与三角形是否相交
 * @note
 * 1.比基础版本更鲁棒，适合处理浮点误差
 * 2.自动排除端点与顶点重合或接近的情况
 * 3.依赖lineTriIntersection核心检测函数
 * 4.适用于各种尺度的几何模型
 *
 */
Tiger_API bool lineTriIntersectionGeo(const Eigen::RowVector3d &lineStart,
                                      const Eigen::RowVector3d &lineEnd,
                                      const Eigen::RowVector3d &triA,
                                      const Eigen::RowVector3d &triB,
                                      const Eigen::RowVector3d &triC,
                                      double distStart,
                                      double distEnd);
/**
 * @brief 判断两个三角形是否相交（几何容差版本）
 * @param[in] tri1A 第一个三角形的顶点A坐标
 * @param[in] tri1B 第一个三角形的顶点B坐标
 * @param[in] tri1C 第一个三角形的顶点C坐标
 * @param[in] tri2A 第二个三角形的顶点A坐标
 * @param[in] tri2B 第二个三角形的顶点B坐标
 * @param[in] tri2C 第二个三角形的顶点C坐标
 * @return bool 两个三角形是否相交
 */
Tiger_API bool triTriIntersectionGeo(const Eigen::RowVector3d &tri1A,
                                     const Eigen::RowVector3d &tri1B,
                                     const Eigen::RowVector3d &tri1C,
                                     const Eigen::RowVector3d &tri2A,
                                     const Eigen::RowVector3d &tri2B,
                                     const Eigen::RowVector3d &tri2C);
/**
 * @brief 判断两条2D线段是否相交（带几何容差处理）
 * @param[in] line1Start 第一条线段的起点坐标
 * @param[in] line1End 第一条线段的终点坐标
 * @param[in] line2Start 第二条线段的起点坐标
 * @param[in] line2End 第二条线段的终点坐标
 * @return bool 两条线段是否相交
 */
Tiger_API bool lineLine2DIntersection(const Eigen::Vector2d &line1Start,
                                      const Eigen::Vector2d &line1End,
                                      const Eigen::Vector2d &line2Start,
                                      const Eigen::Vector2d &line2End);

/**
 * @brief 计算点到线段的最短距离点
 * @param[in] point 目标点坐标
 * @param[in] segmentStart 线段起点坐标
 * @param[in] segmentEnd 线段终点坐标
 * @return Eigen::RowVector3d 线段上距离目标点最近的点
 */
Tiger_API Eigen::RowVector3d findClosestPointOnSegment(const Eigen::RowVector3d &point,
                                                       const Eigen::RowVector3d &segmentStart,
                                                       const Eigen::RowVector3d &segmentEnd);
} // namespace TiGER
