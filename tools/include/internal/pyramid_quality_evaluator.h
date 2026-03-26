#pragma once

#include "mesh_quality_evaluator.hpp"

namespace TiGER {
class Tiger_INTERNAL PyramidQualityEvaluator : public MeshQualityEvaluator {
public:
    using SuperClass = MeshQualityEvaluator;
    using MatrixX5i = Eigen::Matrix<int, -1, 5>;

    explicit PyramidQualityEvaluator();
    explicit PyramidQualityEvaluator(const MatrixX3d &V, const MatrixX5i &F);

    void evaluate() override;
    void init(const MatrixX3d &V, const MatrixXi &F);
    std::unique_ptr<Metric> getMetric() const override
    {
        return std::make_unique<PyramidMetric>(metric_);
    }

    DECLARE_GEOMETRIC_FUNCTIONS(volume, PYRAMID_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(scaledJacobian, PYRAMID_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(shape, PYRAMID_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(equiangleSkew, PYRAMID_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(jacobian, PYRAMID_PARAMS);
    // DECLARE_GEOMETRIC_FUNCTIONS(orthogonal, PYRAMID_PARAMS);
    double orthogonal(int pyrID);

private:
    Eigen::Matrix<double, 8, 1> edgeLength(const Vector3d &a,
                                           const Vector3d &b,
                                           const Vector3d &c,
                                           const Vector3d &d,
                                           const Vector3d &e);
    std::array<Eigen::Vector3d, 8> edgeNorm(const Vector3d &a,
                                            const Vector3d &b,
                                            const Vector3d &c,
                                            const Vector3d &d,
                                            const Vector3d &e);

    void initVolumes();
    void initEdges();

    void computeVolume();
    void computeScaledJacobian();
    void computeShape();
    void computeEquiangleSkew();
    void computeJacobian();
    void computeOrthogonal();

private:
    PyramidMetric metric_;
    MatrixX5i F_;
    std::vector<double> volumes_;
    std::vector<double> jacobians_;
    std::vector<double> orthogonals_;
    std::vector<std::array<Eigen::Vector3d, 8>> ENs_;
    std::vector<Eigen::Matrix<double, 8, 1>> ELs_;
};

} // namespace TiGER
