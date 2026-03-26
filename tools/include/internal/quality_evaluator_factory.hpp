#pragma once

#include "mesh_quality_evaluator.hpp"
#include "quad_quality_evaluator.h"
#include "pyramid_quality_evaluator.h"
#include "prism_quality_evaluator.h"
#include "quality_metric.h"
#include "tetra_quality_evaluator.h"
#include "tri_quality_evaluator.h"
#include "volume_quality_evaluator.h"

#include <fstream>

namespace TiGER {
class QualityEvaluatorFactory {
public:
    static std::unique_ptr<MeshQualityEvaluator> create(const TiGER::MetricType &type)
    {
        switch (type) {
            case TiGER::MetricType::TRI:
                return std::make_unique<TriQualityEvaluator>();
            case TiGER::MetricType::QUAD:
                return std::make_unique<QuadQualityEvaluator>();
            case TiGER::MetricType::TETRA:
                return std::make_unique<TetraQualityEvaluator>();
            case TiGER::MetricType::PRISM:
                return std::make_unique<PrismQualityEvaluator>();
            case TiGER::MetricType::PYRAMID:
                return std::make_unique<PyramidQualityEvaluator>();
            case TiGER::MetricType::MIXED:
                return std::make_unique<VolumeQualityEvaluator>();
        }
    }
};
} // namespace TiGER
