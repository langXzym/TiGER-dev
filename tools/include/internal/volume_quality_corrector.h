// internal/volume_quality_corrector.h
#pragma once

#include "internal/volume_quality_evaluator.h"
#include "quality_optimization_parameters.h"

#include <array>
#include <vector>

namespace TiGER {

class VolumeQualityCorrector : public VolumeQualityEvaluator {
public:
    using SuperClass = VolumeQualityEvaluator;

    VolumeQualityCorrector() = default;

    struct PrismIO {
        int cellID;
        std::array<int, 3> out;
        std::array<int, 3> in;
    };

    void init(const MatrixX3d &V,
              const std::vector<int> &conn,
              const std::vector<int> &offset,
              const std::vector<MetricType> &types,
              const std::vector<int> &kind,
              const std::vector<std::array<int, 3>> &surfaceTris,
              const QualityOptimizationParameters &args);

    bool correct();

    void getResult(MatrixX3d &V) const { V = V_; }

    const std::vector<std::vector<PrismIO>> &prismChains() const { return prismChains_; }

private:
    bool correctOne(const PrismIO &pio);

private:
    QualityOptimizationParameters args_;
    std::vector<std::vector<PrismIO>> prismChains_;
    std::vector<int> kind_;
};

} // namespace TiGER
