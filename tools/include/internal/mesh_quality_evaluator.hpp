#pragma once

#include "../tools/include/quality_metric.h"
#include "common/definitions.h"

#include <Eigen/Dense>
#include <iostream>

#define DECLARE_GEOMETRIC_FUNCTIONS(FUNCTION_NAME, GEOMETRY_TYPE)     \
public:                                                               \
    static double FUNCTION_NAME(const std::vector<arrayd3> &coords);  \
    static double FUNCTION_NAME(const std::vector<Vector3d> &coords); \
    static double FUNCTION_NAME(GEOMETRY_TYPE);                       \
                                                                      \
protected:
#define TETRAHEDRON_PARAMS \
    const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d
#define PYRAMID_PARAMS \
    const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d, const Vector3d &e
#define PRISM_PARAMS                                                                               \
    const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d, const Vector3d &e, \
        const Vector3d &f
#define HEXAHEDRON_PARAMS                                                                          \
    const Vector3d &a, const Vector3d &b, const Vector3d &c, const Vector3d &d, const Vector3d &e, \
        const Vector3d &f, const Vector3d &g, const Vector3d &h

#define MQE_DECLARE_PROPERTY(TYPE, NAME, ...)                           \
public:                                                                 \
    [[nodiscard]] auto NAME() const -> const TYPE & { return NAME##_; } \
    auto NAME(TYPE value) -> decltype(*this) &                          \
    {                                                                   \
        NAME##_ = value;                                                \
        return *this;                                                   \
    }                                                                   \
                                                                        \
protected:                                                              \
    TYPE NAME##_ { __VA_ARGS__ }

namespace TiGER {

struct Vertex {
    int id;
    int type;
    bool alive;
    Eigen::Vector3d coord;
    std::vector<int> connectedCells;
};
struct Cell {
    int id;
    bool alive;
    MetricType type;
    std::vector<int> vertices;
};

class Tiger_INTERNAL MeshQualityEvaluator {
public:
    using Vector3d = Eigen::Vector3d;
    using Matrix3d = Eigen::Matrix3d;
    using MatrixX3d = Eigen::MatrixX3d;
    using MatrixXi = Eigen::MatrixXi;

    using MatrixX4i = Eigen::Matrix<int, -1, 4>; // 四面体
    using MatrixX5i = Eigen::Matrix<int, -1, 5>; // 金字塔
    using MatrixX6i = Eigen::Matrix<int, -1, 6>; // 三棱柱
    using MatrixX8i = Eigen::Matrix<int, -1, 8>; // 六面体

    using arrayd3 = std::array<double, 3>;

    static constexpr const double pi = 3.141592653589793238462643383279502884;
    static constexpr const double sqrt2 = 1.4142135623730951;
    static constexpr const double sqrt3 = 1.7320508075688772;
    static constexpr const double sqrt6 = 2.449489742783178;
    static constexpr const double normalCoeff = 180.0 / pi;
    static constexpr const double MQE_DBL_MAX = 1E+16;
    static constexpr const double MQE_DBL_MIN = 1E-16;
    static constexpr const double EPS = 1E-5;
    static constexpr const int MAXLINESEARCHITER = 10; // 最大线搜索迭代次数

    enum VertexType {
        // INPUT = 0x0,   // 原始输入的点
        FIXED = 0x1,   // 角上的点
        SEGMENT = 0x2, // 边上的点
        FACE = 0x4,    // 面上的点
        FREE = 0x8     // 自由移动的点
    };

    explicit MeshQualityEvaluator() { defaultVerdict_ = true; }
    explicit MeshQualityEvaluator(const MetricType &type, const MatrixX3d &V)
        : type_(type)
        , V_(V)
    {
        defaultVerdict_ = true;
    }

    virtual void init(const MetricType &type, const MatrixX3d &V)
    {
        type_ = type;
        V_ = V;
    }
    virtual void init(const MatrixX3d &V,
                      const std::vector<int> &conn,
                      const std::vector<int> &offset,
                      const std::vector<MetricType> &types)
    {
        V_ = V;
        conn_ = conn;
        offset_ = offset;
        types_ = types;
    }
    virtual void init(const MatrixX3d &V,
                      const std::vector<Vertex> &vertices,
                      const std::vector<Cell> &cells)
    {
        V_ = V;
        vertices_ = vertices;
        cells_ = cells;
    }

    void setDefultVerdict(bool default1) { defaultVerdict_ = default1; }
    bool defaultVerdict() { return defaultVerdict_; }

    MetricType type() const { return type_; }

    virtual void init(const MatrixX3d &V, const MatrixXi &F) = 0;
    virtual void evaluate() = 0;
    virtual std::unique_ptr<Metric> getMetric() const = 0;

protected:
    // 几何类型
    MetricType type_;
    MatrixX3d V_;
    bool defaultVerdict_;
    std::vector<int> conn_;
    std::vector<int> offset_;
    std::vector<MetricType> types_;

    std::vector<Vertex> vertices_;
    std::vector<Cell> cells_;

    // 使用Eigen的向量运算
    double dot(const Vector3d &a, const Vector3d &b) const { return a.dot(b); }

    static Vector3d cross(const Vector3d &a, const Vector3d &b) { return a.cross(b); }

    double length(const Vector3d &v) const { return v.norm(); }

    double lengthSquared(const Vector3d &v) const { return v.squaredNorm(); }

    // 计算两点间距离
    double distance(const Vector3d &a, const Vector3d &b) const { return (a - b).norm(); }

    // 角度计算
    double angle(const Vector3d &a, const Vector3d &b) const
    {
        double lenA = a.norm();
        double lenB = b.norm();
        if (lenA < std::numeric_limits<double>::min() ||
            lenB < std::numeric_limits<double>::min()) {
            return 0.0;
        }
        double cosTheta = a.dot(b) / (lenA * lenB);
        cosTheta = std::max(-1.0, std::min(1.0, cosTheta)); // 确保在有效范围内
        return acos(cosTheta) * 180.0 / acos(-1);
    }

    // 计算相邻边之间的夹角（带修正因子）
    static double angle(const Vector3d &a, const Vector3d &b, double alpha)
    {
        // 检查边长度是否过小（接近零）
        const double aNorm = a.norm();
        const double bNorm = b.norm();

        if (aNorm <= std::numeric_limits<double>::min() ||
            bNorm <= std::numeric_limits<double>::min()) {
            return 0.0; // 返回0度，避免除零错误
        }

        // 计算修正因子 si
        const int si = (alpha < 0) ? 1 : 0;

        // 计算点积和夹角（弧度）
        const double dotProduct = -a.dot(b); // 注意负号
        const double cosTheta = dotProduct / (aNorm * bNorm);

        // 限制cos值在有效范围内[-1, 1]
        const double clampedCos = std::max(-1.0, std::min(1.0, cosTheta));

        const double thetaRad = std::acos(clampedCos);

        // 应用修正公式：θ_i = (-1)^si * arccos(...) * (180/π) + 360° * si
        const double sign = (si == 0) ? 1.0 : -1.0;
        const double thetaDeg = sign * thetaRad * (180.0 / std::acos(-1)) + 360.0 * si;

        return thetaDeg;
    }

    // 计算矩阵条件数
    double conditionNumber(const Matrix3d &mat) const
    {
        Eigen::JacobiSVD<Matrix3d> svd(mat);
        double cond =
            svd.singularValues()(0) / svd.singularValues()(svd.singularValues().size() - 1);
        return std::isnan(cond) ? std::numeric_limits<double>::max() : cond;
    }

    double equiangleSkew(const Vector3d &a, const Vector3d &b, const Vector3d &c) const
    {
        Vector3d ab = b - a;
        Vector3d bc = c - b;
        Vector3d ac = c - a;
        double angleA = std::acos(ab.dot(ac) / (ab.norm() * ac.norm()));
        double angleB = std::acos((-ab).dot(bc) / ((-ab).norm() * bc.norm()));
        double angleC = std::acos(ac.dot(bc) / (ab.norm() * bc.norm()));
        double minAngle = std::min({angleA, angleB, angleC});
        double maxAngle = std::max({angleA, angleB, angleC});
        double maxSkew = (maxAngle - 60.0) / 120.0;
        double minSkew = (60.0 - minAngle) / 60.0;
        if (maxSkew > minSkew) {
            return maxSkew;
        }
        return minSkew;
    }

    double equiangleSkew(const Vector3d &a,
                         const Vector3d &b,
                         const Vector3d &c,
                         const Vector3d &d) const
    {
        Vector3d edges[4];
        edges[0] = b - a; // AB
        edges[1] = c - b; // BC
        edges[2] = d - c; // CD
        edges[3] = a - d; // DA

        // 计算各边长度
        double maxAngle = 0.0;
        double minAngle = 360.0;
        double lengths[4];
        for (int i = 0; i < 4; ++i) {
            lengths[i] = edges[i].norm();
            if (lengths[i] <= std::numeric_limits<double>::min()) {
                minAngle = 360.0;
                maxAngle = 0.0;
            }
        }
        for (int i = 0; i < 4; ++i) {
            int j = (i + 1) % 4;
            double cosAngle = -edges[i].dot(edges[j]) / (lengths[i] * lengths[j]);
            // 确保cos值在有效范围内[-1,1]，防止浮点误差
            cosAngle = std::max(-1.0, std::min(1.0, cosAngle));
            double angle = std::acos(cosAngle) * 180.0 / pi;

            minAngle = std::min(angle, minAngle);
            maxAngle = std::max(angle, maxAngle);
        }

        minAngle = std::max(minAngle, -std::numeric_limits<double>::max());
        minAngle = std::min(minAngle, std::numeric_limits<double>::max());

        maxAngle = std::max(maxAngle, -std::numeric_limits<double>::max());
        maxAngle = std::min(maxAngle, std::numeric_limits<double>::max());

        double areas[4];
        areas[0] = (b - a).cross(c - a).norm() / 2.0; // ABC
        areas[1] = (c - b).cross(d - b).norm() / 2.0; // BCD
        areas[2] = (d - c).cross(a - c).norm() / 2.0; // CDA
        areas[3] = (a - d).cross(b - d).norm() / 2.0; // DAB
        if (areas[0] < 0 || areas[1] < 0 || areas[2] < 0 || areas[3] < 0) {
            maxAngle = 360.0 - maxAngle;
        }

        double maxSkew = (maxAngle - 90.0) / 90.0;
        double minSkew = (90.0 - minAngle) / 90.0;
        if (maxSkew > minSkew) {
            return maxSkew;
        }
        return minSkew;
    }

    double aspectFrobenius(const Vector3d &a,
                           const Vector3d &b,
                           const Vector3d &c,
                           const Vector3d &d) const
    {
        Vector3d ab = b - a;
        Vector3d ac = c - a;
        Vector3d ad = d - a;
        double denominator = ab.dot(ac.cross(ad));
        denominator *= denominator;
        denominator *= 2.;
        denominator = 3. * std::pow(denominator, 1. / 3.);
        if (denominator < MQE_DBL_MIN) {
            return MQE_DBL_MAX;
        }

        double numerator = ab.squaredNorm() + ac.squaredNorm() + ad.squaredNorm();
        numerator *= 1.5;
        numerator -= ab.dot(ac) + ab.dot(ad) + ac.dot(ad);
        return fixRange(numerator / denominator);
    }

    double quadStretch(const Eigen::Vector3d &a,
                       const Eigen::Vector3d &b,
                       const Eigen::Vector3d &c,
                       const Eigen::Vector3d &d) const
    {
        // 计算四条边向量
        Vector3d edges[4];
        edges[0] = b - a; // AB
        edges[1] = c - b; // BC
        edges[2] = d - c; // CD
        edges[3] = a - d; // DA

        // 计算各边长度的平方
        double lengths2[4];
        for (int i = 0; i < 4; ++i) {
            lengths2[i] = edges[i].squaredNorm();
        }

        // 计算两条对角线
        Vector3d diag02 = c - a; // AC对角线
        Vector3d diag13 = d - b; // BD对角线

        // 取最大对角线的平方长度
        double maxDiag2 = std::max(diag02.squaredNorm(), diag13.squaredNorm());

        if (maxDiag2 < std::numeric_limits<double>::min()) {
            return std::numeric_limits<double>::max();
        }

        // 找到最短边的平方长度
        double minEdge2 = std::min({lengths2[0], lengths2[1], lengths2[2], lengths2[3]});

        // 计算拉伸度量
        double stretch = sqrt2 * std::sqrt(minEdge2 / maxDiag2);

        return std::min(stretch, std::numeric_limits<double>::max());
    }

    static double fixRange(double x)
    {
        if (std::isnan(x)) {
            x = MQE_DBL_MAX;
        }
        if (x >= MQE_DBL_MAX) {
            return MQE_DBL_MAX;
        }
        if (x <= -MQE_DBL_MAX) {
            return -MQE_DBL_MAX;
        }
        return x;
    }
};

} // namespace TiGER
