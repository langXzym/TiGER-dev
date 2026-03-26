#pragma once

#include "common/mesh_data_struct.h"
#include "quality_optimization_parameters.h"

namespace TiGER {

/**
 * @brief 体网格质量优化
 * @return bool 优化成功/失败
 */
Tiger_API bool optimizeMeshQuality(const TiGER::SurfaceMesh &surfInput,
                                   const TiGER::VolumeMesh &volInput,
                                   const TiGER::QualityOptimizationParameters &args,
                                   TiGER::VolumeMesh &output);

} // namespace TiGER
