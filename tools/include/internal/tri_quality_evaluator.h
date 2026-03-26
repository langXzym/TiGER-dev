#pragma once

#include "mesh_quality_evaluator.hpp"

namespace TiGER {
class Tiger_API TriQualityEvaluator : public MeshQualityEvaluator {
public:
    using SuperClass = MeshQualityEvaluator;
    using MatrixX3i = Eigen::MatrixX3i;

    explicit TriQualityEvaluator();
    explicit TriQualityEvaluator(const MatrixX3d &V, const MatrixX3i &F);

    void evaluate() override;
    void init(const MatrixX3d &V, const MatrixXi &F);
    std::unique_ptr<Metric> getMetric() const override
    {
        return std::make_unique<TriMetric>(metric_);
    }

    static double area(const std::vector<arrayd3> &coords);
    static double area(const std::vector<Vector3d> &coords);
    static double area(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double aspectRatio(const std::vector<arrayd3> &coords);
    static double aspectRatio(const std::vector<Vector3d> &coords);
    static double aspectRatio(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double aspectFrobenius(const std::vector<arrayd3> &coords);
    static double aspectFrobenius(const std::vector<Vector3d> &coords);
    static double aspectFrobenius(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double condition(const std::vector<arrayd3> &coords);
    static double condition(const std::vector<Vector3d> &coords);
    static double condition(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double distortion(const std::vector<arrayd3> &coords);
    static double distortion(const std::vector<Vector3d> &coords);
    static double distortion(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double equiangleSkew(const std::vector<arrayd3> &coords);
    static double equiangleSkew(const std::vector<Vector3d> &coords);
    static double equiangleSkew(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double edgeRatio(const std::vector<arrayd3> &coords);
    static double edgeRatio(const std::vector<Vector3d> &coords);
    static double edgeRatio(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double minimumAngle(const std::vector<arrayd3> &coords);
    static double minimumAngle(const std::vector<Vector3d> &coords);
    static double minimumAngle(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double maximumAngle(const std::vector<arrayd3> &coords);
    static double maximumAngle(const std::vector<Vector3d> &coords);
    static double maximumAngle(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double scaledJacobian(const std::vector<arrayd3> &coords);
    static double scaledJacobian(const std::vector<Vector3d> &coords);
    static double scaledJacobian(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double radiusRatio(const std::vector<arrayd3> &coords);
    static double radiusRatio(const std::vector<Vector3d> &coords);
    static double radiusRatio(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double relativeSizeSquared(const std::vector<arrayd3> &coords, double avgArea);
    static double relativeSizeSquared(const std::vector<Vector3d> &coords, double avgArea);
    static double relativeSizeSquared(const Vector3d &a,
                                      const Vector3d &b,
                                      const Vector3d &c,
                                      double avgArea);

    static double shape(const std::vector<arrayd3> &coords);
    static double shape(const std::vector<Vector3d> &coords);
    static double shape(const Vector3d &a, const Vector3d &b, const Vector3d &c);

    static double shapeAndSize(const std::vector<arrayd3> &coords, double avgArea);
    static double shapeAndSize(const std::vector<Vector3d> &coords, double avgArea);
    static double shapeAndSize(const Vector3d &a,
                               const Vector3d &b,
                               const Vector3d &c,
                               double avgArea);

    static double stretch(const std::vector<arrayd3> &coords);
    static double stretch(const std::vector<Vector3d> &coords);
    static double stretch(const Vector3d &a, const Vector3d &b, const Vector3d &c);

private:
    static Eigen::Vector3d edgeLength(const Vector3d &a,
                                                           const Vector3d &b,
                                                           const Vector3d &c);

    static std::array<Eigen::Vector3d, 3> edgeNorm(const Vector3d &a,
                                                                        const Vector3d &b,
                                                                        const Vector3d &c);

    void initEdges();
    void initJacobians();

    void computeArea();
    void computeAspectRatio();
    void computeAspectFrobenius();
    void computeCondition();
    void computeDistortion();
    void computeEdgeRatio();
    void computeEquiangleSkew();
    void computeMaximumAngle();
    void computeMinimumAngle();
    void computeScaledJacobian();
    void computeRadiusRatio();
    void computeRelativeSizeSquared();
    void computeShape();
    void computeShapeAndSize();
    void computeStretch();

private:
    TriMetric metric_;
    MatrixX3i F_;
    Eigen::MatrixX3d J_;
    std::vector<std::array<Eigen::Vector3d, 3>> ENs_;
    std::vector<Eigen::Vector3d> ELs_;

    MQE_DECLARE_PROPERTY(std::vector<double>, areas);
    MQE_DECLARE_PROPERTY(std::vector<double>, aspectRatio);
    MQE_DECLARE_PROPERTY(std::vector<double>, maximumAngle);
    MQE_DECLARE_PROPERTY(std::vector<double>, minimumAngle);
    MQE_DECLARE_PROPERTY(std::vector<double>, conditions);
    MQE_DECLARE_PROPERTY(std::vector<double>, shape);
    MQE_DECLARE_PROPERTY(std::vector<double>, relativeSizeSquared);
};

} // namespace TiGER
