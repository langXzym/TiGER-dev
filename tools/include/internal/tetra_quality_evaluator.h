#pragma once

#include "mesh_quality_evaluator.hpp"

#include "fenwick.hpp"

namespace TiGER {
class Tiger_INTERNAL TetraQualityEvaluator : public MeshQualityEvaluator {
public:
    using SuperClass = MeshQualityEvaluator;
    using MatrixX4i = Eigen::MatrixX4i;

    explicit TetraQualityEvaluator();
    explicit TetraQualityEvaluator(const MatrixX3d &V, const MatrixX4i &F);

    void evaluate() override;
    void init(const MatrixX3d &V, const MatrixXi &F);
    std::unique_ptr<Metric> getMetric() const override
    {
        return std::make_unique<TetraMetric>(metric_);
    }

    DECLARE_GEOMETRIC_FUNCTIONS(edgeRatio, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(aspectBeta, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(aspectDelta, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(aspectFrobenius, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(aspectGamma, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(aspectRatio, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(collapseRatio, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(condition, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(distortion, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(equiangleSkew, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(equivolumeSkew, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(jacobian, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(minimumAngle, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(radiusRatio, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(relativeSizeSquared, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(scaledJacobian, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(shape, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(shapeAndSize, TETRAHEDRON_PARAMS);
    DECLARE_GEOMETRIC_FUNCTIONS(volume, TETRAHEDRON_PARAMS);
    // DECLARE_GEOMETRIC_FUNCTIONS(orthogonal, TETRAHEDRON_PARAMS);
    double orthogonal(int tetID);
    DECLARE_GEOMETRIC_FUNCTIONS(area, TETRAHEDRON_PARAMS);

protected:
    void update(int tetId);

private:
    static std::array<Eigen::Vector3d, 6> edgeNorme(const Vector3d &a,
                                                    const Vector3d &b,
                                                    const Vector3d &c,
                                                    const Vector3d &d);

    static Eigen::Matrix<double, 6, 1> edgeLength(const Vector3d &a,
                                                  const Vector3d &b,
                                                  const Vector3d &c,
                                                  const Vector3d &d);

    void initEdges();
    void initAreas();

    void computeEdgeRatio();
    void computeAspectBeta();
    void computeAspectDelta();
    void computeAspectFrobenius();
    void computeAspectGamma();
    void computeAspectRatio();
    void computeCollapseRatio();
    void computeCondition();
    void computeDistortion();
    void computeEquiangleSkew();
    void computeEquivolumeSkew();
    void computeJacobian();
    void computeMinimumAngle();
    void computeRadiusRatio();
    void computeRelativeSizeSquared();
    void computeScaledJacobian();
    void computeShape();
    void computeShapeAndSize();
    void computeVolume();
    void computeOrthogonalQuality();

protected:
    TetraMetric metric_;
    MatrixX4i F_;
    MQE_DECLARE_PROPERTY(std::vector<double>, areas);
    MQE_DECLARE_PROPERTY(std::vector<double>, volumes);
    MQE_DECLARE_PROPERTY(FenwickKth<double>, equiangleSkew);
    MQE_DECLARE_PROPERTY(Fenwick<double>, equivolumeSkew);
    MQE_DECLARE_PROPERTY(std::vector<double>, relativeSizeSquareds);
    MQE_DECLARE_PROPERTY(std::vector<double>, shapes);
    MQE_DECLARE_PROPERTY(std::vector<double>, orthogonals);
    MQE_DECLARE_PROPERTY(std::vector<std::vector<int>>, tetNeighbors_);

    std::vector<std::array<Eigen::Vector3d, 6>> ENs_;
    std::vector<Eigen::Matrix<double, 6, 1>> ELs_;
};

} // namespace TiGER
