#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 将四边形表面网格转换为金字塔形体积网格并生成对应表面网格
 * @param[in] input 输入表面网格（包含三角形和四边形面片）
 * @param[out] volOutput 输出体积网格（金字塔元素存储）
 * @param[out] surfOutput 输出表面网格（包含原始面片和新生成三角形）
 * @warning 要求输入四边形必须为平面四边形，否则生成的金字塔形状可能异常
 */
Tiger_API void pyramidSurface(const TiGER::SurfaceMesh &input,
                              TiGER::VolumeMesh &volOutput,
                              TiGER::SurfaceMesh &surfOutput);
} // namespace TiGER
