#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 合并线网格中的重复单元
 * @param[in, out] mesh 表面网格对象（输入输出参数）
 */
Tiger_API void mergeElements(TiGER::LineMesh &mesh);

/**
 * @brief 合并面网格中的重复单元
 * @param[in, out] mesh 表面网格对象（输入输出参数）
 */
Tiger_API void mergeElements(TiGER::SurfaceMesh &mesh);

/**
 * @brief 合并面网格中的重复单元
 * @param[in, out] mesh 表面网格对象（输入输出参数）
 */
Tiger_API void mergeElements(TiGER::VolumeMesh &mesh);
} // namespace TiGER
