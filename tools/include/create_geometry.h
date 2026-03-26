#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "liwgeom/geometry_data_struct.h"

namespace TiGER {

/**
 * @brief 创建直线几何曲线对象
 * @param[in] p0 直线起点坐标
 * @param[in] p1 直线终点坐标
 * @param[out] line 输出的几何曲线对象
 * @note
 * 1.根据两点创建直线几何曲线
 * 2.设置曲线的各种计算函数：
 *    (1) 位置计算函数(d0Function)
 *    (2) 一阶导数函数(d1Function)
 *    (3) 二阶导数函数(d2Function)
 *    (4) 长度计算函数(getTotalLenthFunction)
 *    (5) 投影函数(projectFunction)
 *    (6) 弧长转坐标函数(arcToCoordinateFunction)
 *
 */
Tiger_API void createGeometryCurve(const std::array<double, 3> &p0,
                                   const std::array<double, 3> &p1,
                                   TiGER::GeometryCurve &line);

/**
 * @brief 创建平面几何曲面对象
 * @param[in] p0 平面原点坐标
 * @param[in] basis1 平面第一个基向量
 * @param[in] basis2 平面第二个基向量
 * @param[out] plane 输出的几何曲面对象
 * @note
 * 1.两个基向量应该线性无关
 * 2.UV参数范围默认为[0,1]×[0,1]
 * 3.平面法向量为basis1×basis2
 *
 * 功能说明：
 * 1.根据原点和两个基向量创建平面几何曲面
 * 2.设置曲面的各种计算函数：
 *    （1） 位置计算函数(d0Function)
 *    （2） 一阶导数函数(d1Function)
 *    （3） 二阶导数函数(d2Function)
 *    （4） UV范围函数(getUVScaleFunction)
 *    （5） 投影函数(projectFunction)
 *
 */
Tiger_API void createGeometrySurface(const std::array<double, 3> &p0,
                                     const std::array<double, 3> &basis1,
                                     const std::array<double, 3> &basis2,
                                     TiGER::GeometrySurface &plane);
} // namespace TiGER
