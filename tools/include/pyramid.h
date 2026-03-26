#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

namespace TiGER {

/**
 * @brief 将体网格中的金字塔切割成四面体
 *
 * @param[in] input 输入的含有金字塔的体网格
 * @param[out] output 输入的仅含有四面体的体网格
 * @param[in] order
 * 输入三棱柱索引是否有序，TiGER中的金字塔默认有序，若有序，直接进行拆分，若无序则需寻找顶点
 * @detail 不增加坐标
 */
Tiger_API int pyramidToTet(const TiGER::VolumeMesh &input,
                           TiGER::VolumeMesh &output,
                           bool order = true);

} // namespace TiGER
