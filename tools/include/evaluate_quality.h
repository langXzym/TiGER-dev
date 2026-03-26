#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "quality_metric.h"

namespace TiGER {

/**
 * @brief 评估网格质量
 * @param[in] surfMesh 需要评估的网格
 * @param[in] type 需要评估的类型（目前只支持四边形）
 * @param[out] metric 评估结果
 * @example
 *     auto quadMetric = TiGER::evaluateQuality(surfMesh, TiGER::MetricType::QUAD);
 *     quadMetric->print();
 */
Tiger_API std::unique_ptr<TiGER::Metric> evaluateQuality(const TiGER::SurfaceMesh &surfMesh,
                                                         const TiGER::MetricType &type);

Tiger_API std::unique_ptr<TiGER::Metric> evaluateQuality(const TiGER::VolumeMesh &volMesh,
                                                         const TiGER::MetricType &type);

Tiger_API std::vector<std::unique_ptr<TiGER::Metric>> evaluateQualitys(
    const TiGER::SurfaceMesh &surfMesh);

Tiger_API std::vector<std::unique_ptr<TiGER::Metric>> evaluateQualitys(
    const TiGER::VolumeMesh &volMesh);
} // namespace TiGER
