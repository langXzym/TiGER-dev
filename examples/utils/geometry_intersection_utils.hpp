#pragma once

#include "tiger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace geometry_intersection_utils {

using Point3 = std::array<double, 3>;

struct SegmentRef {
    std::size_t line_index = 0;
    std::size_t segment_index = 0;
    Point3 p0{};
    Point3 p1{};
};

inline auto sub(const Point3& lhs, const Point3& rhs) -> Point3
{
    return Point3{lhs[0] - rhs[0], lhs[1] - rhs[1], lhs[2] - rhs[2]};
}

inline auto dot(const Point3& lhs, const Point3& rhs) -> double
{
    return lhs[0] * rhs[0] + lhs[1] * rhs[1] + lhs[2] * rhs[2];
}

inline auto cross(const Point3& lhs, const Point3& rhs) -> Point3
{
    return Point3{lhs[1] * rhs[2] - lhs[2] * rhs[1],
                  lhs[2] * rhs[0] - lhs[0] * rhs[2],
                  lhs[0] * rhs[1] - lhs[1] * rhs[0]};
}

inline auto norm2(const Point3& value) -> double
{
    return dot(value, value);
}

inline auto distance2(const Point3& lhs, const Point3& rhs) -> double
{
    return norm2(sub(lhs, rhs));
}

inline auto nearly_same_point(const Point3& lhs, const Point3& rhs, const double tol) -> bool
{
    return distance2(lhs, rhs) <= tol * tol;
}

inline auto closest_distance2_between_segments(const Point3& p0,
                                               const Point3& p1,
                                               const Point3& q0,
                                               const Point3& q1,
                                               double& s,
                                               double& t) -> double
{
    const Point3 u = sub(p1, p0);
    const Point3 v = sub(q1, q0);
    const Point3 w = sub(p0, q0);

    const double a = dot(u, u);
    const double b = dot(u, v);
    const double c = dot(v, v);
    const double d = dot(u, w);
    const double e = dot(v, w);
    const double denom = a * c - b * b;
    const double eps = 1e-16;

    double s_n = 0.0;
    double s_d = denom;
    double t_n = 0.0;
    double t_d = denom;

    if (denom < eps) {
        s_n = 0.0;
        s_d = 1.0;
        t_n = e;
        t_d = c;
    } else {
        s_n = b * e - c * d;
        t_n = a * e - b * d;

        if (s_n < 0.0) {
            s_n = 0.0;
            t_n = e;
            t_d = c;
        } else if (s_n > s_d) {
            s_n = s_d;
            t_n = e + b;
            t_d = c;
        }
    }

    if (t_n < 0.0) {
        t_n = 0.0;
        if (-d < 0.0) {
            s_n = 0.0;
        } else if (-d > a) {
            s_n = s_d;
        } else {
            s_n = -d;
            s_d = a;
        }
    } else if (t_n > t_d) {
        t_n = t_d;
        if ((-d + b) < 0.0) {
            s_n = 0.0;
        } else if ((-d + b) > a) {
            s_n = s_d;
        } else {
            s_n = -d + b;
            s_d = a;
        }
    }

    s = (std::fabs(s_n) < eps ? 0.0 : s_n / s_d);
    t = (std::fabs(t_n) < eps ? 0.0 : t_n / t_d);

    const Point3 d_p = Point3{w[0] + s * u[0] - t * v[0],
                              w[1] + s * u[1] - t * v[1],
                              w[2] + s * u[2] - t * v[2]};
    return dot(d_p, d_p);
}

inline auto collinear_overlap_is_problematic(const SegmentRef& lhs,
                                             const SegmentRef& rhs,
                                             const double tol) -> bool
{
    const Point3 u = sub(lhs.p1, lhs.p0);
    const Point3 v = sub(rhs.p1, rhs.p0);
    const double u_len2 = norm2(u);
    const double v_len2 = norm2(v);
    if (u_len2 <= tol * tol || v_len2 <= tol * tol) {
        return false;
    }

    const double u_len = std::sqrt(u_len2);
    const double v_len = std::sqrt(v_len2);
    const double cross_uv = std::sqrt(norm2(cross(u, v)));
    const double cross_uq0 = std::sqrt(norm2(cross(u, sub(rhs.p0, lhs.p0))));
    const double cross_uq1 = std::sqrt(norm2(cross(u, sub(rhs.p1, lhs.p0))));
    const double scaled_tol = tol * std::max(1.0, std::max(u_len, v_len));

    if (cross_uv > scaled_tol * v_len) return false;
    if (cross_uq0 > scaled_tol * u_len) return false;
    if (cross_uq1 > scaled_tol * u_len) return false;

    const double t0 = dot(sub(rhs.p0, lhs.p0), u) / u_len2;
    const double t1 = dot(sub(rhs.p1, lhs.p0), u) / u_len2;
    const double overlap_lo = std::max(0.0, std::min(t0, t1));
    const double overlap_hi = std::min(1.0, std::max(t0, t1));
    const double param_tol = tol / std::max(u_len, tol);

    if (overlap_hi < overlap_lo - param_tol) return false;
    if (overlap_hi - overlap_lo > param_tol) return true;
    return false;
}

inline auto segments_intersect_improperly(const SegmentRef& lhs,
                                          const SegmentRef& rhs,
                                          const double tol) -> bool
{
    if (collinear_overlap_is_problematic(lhs, rhs, tol)) {
        return true;
    }

    double s = 0.0;
    double t = 0.0;
    const double dist2 = closest_distance2_between_segments(
        lhs.p0, lhs.p1, rhs.p0, rhs.p1, s, t);
    if (dist2 > tol * tol) {
        return false;
    }

    const double lhs_len = std::sqrt(std::max(norm2(sub(lhs.p1, lhs.p0)), tol * tol));
    const double rhs_len = std::sqrt(std::max(norm2(sub(rhs.p1, rhs.p0)), tol * tol));
    const double lhs_param_tol = tol / lhs_len;
    const double rhs_param_tol = tol / rhs_len;

    const bool lhs_at_endpoint = (s <= lhs_param_tol) || (s >= 1.0 - lhs_param_tol);
    const bool rhs_at_endpoint = (t <= rhs_param_tol) || (t >= 1.0 - rhs_param_tol);

    const bool shares_endpoint =
        nearly_same_point(lhs.p0, rhs.p0, tol) || nearly_same_point(lhs.p0, rhs.p1, tol) ||
        nearly_same_point(lhs.p1, rhs.p0, tol) || nearly_same_point(lhs.p1, rhs.p1, tol);

    if (lhs_at_endpoint && rhs_at_endpoint && shares_endpoint) {
        return false;
    }

    return true;
}

inline auto collect_segments(const std::vector<TiGER::LineMesh>& boundaries)
    -> std::vector<SegmentRef>
{
    std::vector<SegmentRef> segments;
    for (std::size_t line_index = 0; line_index < boundaries.size(); ++line_index) {
        const TiGER::LineMesh& line = boundaries[line_index];
        if (line.coord.size() < 2) {
            continue;
        }

        if (!line.segments.empty()) {
            for (std::size_t segment_index = 0; segment_index < line.segments.size(); ++segment_index) {
                const int p0_index = line.segments[segment_index][0];
                const int p1_index = line.segments[segment_index][1];
                if (p0_index < 0 || p1_index < 0 ||
                    p0_index >= static_cast<int>(line.coord.size()) ||
                    p1_index >= static_cast<int>(line.coord.size()) ||
                    p0_index == p1_index) {
                    continue;
                }
                segments.push_back(SegmentRef{line_index,
                                              segment_index,
                                              line.coord[p0_index],
                                              line.coord[p1_index]});
            }
            continue;
        }

        for (std::size_t point_index = 1; point_index < line.coord.size(); ++point_index) {
            segments.push_back(SegmentRef{line_index,
                                          point_index - 1,
                                          line.coord[point_index - 1],
                                          line.coord[point_index]});
        }
    }
    return segments;
}

} // namespace geometry_intersection_utils