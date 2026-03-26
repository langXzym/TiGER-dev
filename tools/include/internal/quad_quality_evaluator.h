#pragma once

#include "mesh_quality_evaluator.hpp"

namespace TiGER {
class Tiger_INTERNAL QuadQualityEvaluator : public MeshQualityEvaluator {
public:
    using SuperClass = MeshQualityEvaluator;
    using MatrixX4i = Eigen::MatrixX4i;

    explicit QuadQualityEvaluator();
    explicit QuadQualityEvaluator(const MatrixX3d &V, const MatrixX4i &F);

    void evaluate() override;
    void init(const MatrixX3d &V, const MatrixXi &F);
    std::unique_ptr<Metric> getMetric() const override
    {
        return std::make_unique<QuadMetric>(metric_);
    }

    static double area(const std::vector<arrayd3> &coords);
    static double area(const std::vector<Vector3d> &coords);
    static double area(const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d);

    static double aspectRatio(const std::vector<arrayd3> &coords);
    static double aspectRatio(const std::vector<Vector3d> &coords);
    static double aspectRatio(const Vector3d &a,
                              const Vector3d &b,
                              const Vector3d &c,
                              const Vector3d &d);

    static double condition(const std::vector<arrayd3> &coords);
    static double condition(const std::vector<Vector3d> &coords);
    static double condition(const Vector3d &a,
                            const Vector3d &b,
                            const Vector3d &c,
                            const Vector3d &d);

    static double distortion(const std::vector<arrayd3> &coords);
    static double distortion(const std::vector<Vector3d> &coords);
    static double distortion(const Vector3d &a,
                             const Vector3d &b,
                             const Vector3d &c,
                             const Vector3d &d);

    static double edgeRatio(const std::vector<arrayd3> &coords);
    static double edgeRatio(const std::vector<Vector3d> &coords);
    static double edgeRatio(const Vector3d &a,
                            const Vector3d &b,
                            const Vector3d &c,
                            const Vector3d &d);

    static double jacobian(const std::vector<arrayd3> &coords);
    static double jacobian(const std::vector<Vector3d> &coords);
    static double jacobian(const Vector3d &a,
                           const Vector3d &b,
                           const Vector3d &c,
                           const Vector3d &d);

    static double maxAspectFrobenius(const std::vector<arrayd3> &coords);
    static double maxAspectFrobenius(const std::vector<Vector3d> &coords);
    static double maxAspectFrobenius(const Vector3d &a,
                                     const Vector3d &b,
                                     const Vector3d &c,
                                     const Vector3d &d);

    static double maximumAngle(const std::vector<arrayd3> &coords);
    static double maximumAngle(const std::vector<Vector3d> &coords);
    static double maximumAngle(const Vector3d &a,
                               const Vector3d &b,
                               const Vector3d &c,
                               const Vector3d &d);

    static double maxEdgeRatio(const std::vector<arrayd3> &coords);
    static double maxEdgeRatio(const std::vector<Vector3d> &coords);
    static double maxEdgeRatio(const Vector3d &a,
                               const Vector3d &b,
                               const Vector3d &c,
                               const Vector3d &d);

    static double meanAspectFrobenius(const std::vector<arrayd3> &coords);
    static double meanAspectFrobenius(const std::vector<Vector3d> &coords);
    static double meanAspectFrobenius(const Vector3d &a,
                                      const Vector3d &b,
                                      const Vector3d &c,
                                      const Vector3d &d);

    static double minimumAngle(const std::vector<arrayd3> &coords);
    static double minimumAngle(const std::vector<Vector3d> &coords);
    static double minimumAngle(const Vector3d &a,
                               const Vector3d &b,
                               const Vector3d &c,
                               const Vector3d &d);

    static double oddy(const std::vector<arrayd3> &coords);
    static double oddy(const std::vector<Vector3d> &coords);
    static double oddy(const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d);

    static double radiusRatio(const std::vector<arrayd3> &coords);
    static double radiusRatio(const std::vector<Vector3d> &coords);
    static double radiusRatio(const Vector3d &a,
                              const Vector3d &b,
                              const Vector3d &c,
                              const Vector3d &d);

    static double relativeSizeSquared(const std::vector<arrayd3> &coords, double avgArea);
    static double relativeSizeSquared(const std::vector<Vector3d> &coords, double avgArea);
    static double relativeSizeSquared(const Vector3d &a,
                                      const Vector3d &b,
                                      const Vector3d &c,
                                      const Vector3d &d,
                                      double avgArea);

    static double scaledJacobian(const std::vector<arrayd3> &coords);
    static double scaledJacobian(const std::vector<Vector3d> &coords);
    static double scaledJacobian(const Vector3d &a,
                                 const Vector3d &b,
                                 const Vector3d &c,
                                 const Vector3d &d);

    static double shape(const std::vector<arrayd3> &coords);
    static double shape(const std::vector<Vector3d> &coords);
    static double shape(const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d);

    static double shapeAndSize(const std::vector<arrayd3> &coords, double avgArea);
    static double shapeAndSize(const std::vector<Vector3d> &coords, double avgArea);
    static double shapeAndSize(const Vector3d &a,
                               const Vector3d &b,
                               const Vector3d &c,
                               const Vector3d &d,
                               double avgArea);

    static double skew(const std::vector<arrayd3> &coords);
    static double skew(const std::vector<Vector3d> &coords);
    static double skew(const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d);

    static double stretch(const std::vector<arrayd3> &coords);
    static double stretch(const std::vector<Vector3d> &coords);
    static double stretch(const Vector3d &a,
                          const Vector3d &b,
                          const Vector3d &c,
                          const Vector3d &d);

    static double taper(const std::vector<arrayd3> &coords);
    static double taper(const std::vector<Vector3d> &coords);
    static double taper(const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d);

    static double warpage(const std::vector<arrayd3> &coords);
    static double warpage(const std::vector<Vector3d> &coords);
    static double warpage(const Vector3d &a,
                          const Vector3d &b,
                          const Vector3d &c,
                          const Vector3d &d);

private:
    static Eigen::Vector4d edgeLength(const Vector3d &a,
                                      const Vector3d &b,
                                      const Vector3d &c,
                                      const Vector3d &d);

    static std::array<Eigen::Vector3d, 4> edgeNorm(const Vector3d &a,
                                                   const Vector3d &b,
                                                   const Vector3d &c,
                                                   const Vector3d &d);

    void initAreas();
    void initEdges();
    void initJacobians();

    void computeArea();
    void computeAspectRatio();
    void computeCondition();
    void computeDistortion();
    void computeEdgeRatio();
    void computeJacobian();
    void computeMaxAspectFrobenius();
    void computeMaximumAngle();
    void computeMaxEdgeRatio();
    void computeMeanAspectFrobenius();
    void computeMinimumAngle();
    void computeOddy();
    void computeRadiusRatio();
    void computeRelativeSizeSquared();
    void computeScaledJacobian();
    void computeShape();
    void computeShapeAndSize();
    void computeShear();
    void computeShearAndSize();
    void computeSkew();
    void computeStretch();
    void computeTaper();
    void computeWarpage();

private:
    QuadMetric metric_;
    MatrixX4i F_;
    Eigen::MatrixX4d J_;
    std::vector<double> areas_;
    std::vector<std::array<Eigen::Vector3d, 4>> ENs_;
    std::vector<Eigen::Vector4d> ELs_;
    std::vector<double> relativeSizeSquared_;
    std::vector<double> shapes_;
    std::vector<double> shears_;
};

} // namespace TiGER
