#pragma once

#include "mesh_quality_evaluator.hpp"

namespace TiGER {
class Tiger_INTERNAL PrismQualityEvaluator : public MeshQualityEvaluator {
public:
    using SuperClass = MeshQualityEvaluator;
    using MatrixX6i = Eigen::Matrix<int, -1, 6>;

    explicit PrismQualityEvaluator();
    explicit PrismQualityEvaluator(const MatrixX3d &V, const MatrixX6i &F);

    void evaluate() override;
    void init(const MatrixX3d &V, const MatrixXi &F);
    std::unique_ptr<Metric> getMetric() const override
    {
        return std::make_unique<PrismMetric>(metric_);
    }

    DECLARE_GEOMETRIC_FUNCTIONS(condition, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(distortion, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(edgeRatio, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(equiangleSkew, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(jacobian, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(maxAspectFrobenius, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(maxStretch, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(volume, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(orthogonal, PRISM_PARAMS);
    // double orthogonal(const int ID);
    DECLARE_GEOMETRIC_FUNCTIONS(meanAspectFrobenius, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(scaledJacobian, PRISM_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(shape, PRISM_PARAMS);


private:
    Eigen::Matrix<double, 9, 1> edgeLength(const Vector3d &a,
                                           const Vector3d &b,
                                           const Vector3d &c,
                                           const Vector3d &d,
                                           const Vector3d &e,
                                           const Vector3d &f);

    std::array<Eigen::Vector3d, 9> edgeNorm(const Vector3d &a,
                                            const Vector3d &b,
                                            const Vector3d &c,
                                            const Vector3d &d,
                                            const Vector3d &e,
                                            const Vector3d &f);

    void initVolumes();
    void initEdges();

    void computeVolume();
    void computeCondition();
    void computeDistortion();
    void computeEdgeRatio();
    void computeEquiangleSkew();
    void computeJacobian();
    void computeMaxAspectFrobenius();
    void computeMaxStretch();
    void computeMeanAspectFrobenius();
    void computeScaledJacobian();
    void computeShape();
    void computeOrthogonalQuality();

private:
    PrismMetric metric_;
    MatrixX6i F_;
    std::vector<double> volumes_;
    std::vector<double> jacobians_;
    std::vector<double> orthogonals_;
    std::vector<std::array<Eigen::Vector3d, 9>> ENs_;
    std::vector<Eigen::Matrix<double, 9, 1>> ELs_;
};

} // namespace TiGER
