#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

constexpr int METRIC_OK = 1;
constexpr int METRIC_FAIL = 0;
constexpr int METRIC_UNKNOWN = -1;

#define DEFINE_BASIC_METRIC(name) \
    double name##_min;            \
    double name##_max;            \
    double name##_average;        \
    int name##_min_idx;           \
    int name##_max_idx;

#define DEFINE_EXTENDED_METRIC(name) \
    DEFINE_RANGE_METRIC(name)        \
    double name##_variance;          \
    double name##_standard;

#define DEFINE_SPECIAL_METRIC(name, default_val) \
    double name##_min = default_val;             \
    double name##_max = default_val;             \
    double name##_average = default_val;         \
    int name##_min_idx = -1;                     \
    int name##_max_idx = -1;

#define DEFINE_RANGE_METRIC(name) \
    DEFINE_BASIC_METRIC(name)     \
    int name##_range[10] = {0};

#define DEFINE_ANGLE_METRIC(name) \
    DEFINE_RANGE_METRIC(name)     \
    int name##_feature_count = 0;

namespace TiGER {

struct GridPnt {
    int npoints;
    double *pcoord[3];
};

struct GridCon {
    int nelements;     // ntetra + prism + nhexa + npyra
    int ntetra, nprism, nhex, npyra;
    int nsurfelements; // nstri + nsquad
    int nstri, nsquad;

    int (*tetrapnt)[4];
    int (*prismpnt)[6];
    int (*hexpnt)[8];
    int (*pyrapnt)[5];

    int (*stripnt)[3];
    int (*squadpnt)[4];

    double volumer_min;
    double volumer_max;
    double volumer_average;
    int volumer_min_idx1;
    int volumer_min_idx2;
    int volumer_max_idx1;
    int volumer_max_idx2;

    std::string volumer_min_kind1;
    std::string volumer_min_kind2;
    std::string volumer_max_kind1;
    std::string volumer_max_kind2;

    double arear_min;
    double arear_max;
    double arear_average;
    int arear_min_idx1;
    int arear_min_idx2;
    int arear_max_idx1;
    int arear_max_idx2;

    std::string arear_min_kind1;
    std::string arear_min_kind2;
    std::string arear_max_kind1;
    std::string arear_max_kind2;
};

// tri
struct TriMetricAll {

    DEFINE_RANGE_METRIC(aspect)
    DEFINE_BASIC_METRIC(area)
    DEFINE_ANGLE_METRIC(angle_minimum)
    DEFINE_BASIC_METRIC(angle_maximum)
    DEFINE_BASIC_METRIC(condition)
    DEFINE_EXTENDED_METRIC(scaled_jacobian)
    DEFINE_BASIC_METRIC(shape)
    DEFINE_BASIC_METRIC(relative_size_squared)
    DEFINE_BASIC_METRIC(shape_and_size)
    DEFINE_BASIC_METRIC(distortion)
    DEFINE_EXTENDED_METRIC(edge_ratio)

    DEFINE_RANGE_METRIC(eqangle_skew)
    DEFINE_BASIC_METRIC(radius_ratio)
    DEFINE_BASIC_METRIC(normalized_inradius)

    TriMetricAll()
    {
        eqangle_skew_average = 0;
        eqangle_skew_min = std::numeric_limits<double>::max();
        eqangle_skew_min_idx = -1;
        eqangle_skew_max = std::numeric_limits<double>::min();
        eqangle_skew_max_idx = -1;


    }

    std::string SomeMetric() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+---------------------+------------+------------+------------+------------+--------"
               "----+\n"
            << "| Metric              | Min        | Min Index  | Max        | Max Index  | Avg ± "
               "Std  |\n"
            << "+---------------------+------------+------------+------------+------------+--------"
               "----+\n";

        // Scaled Jacobian行
        oss << "| Scaled Jacobian     | " << std::setw(10) << scaled_jacobian_min << " | "
            << std::setw(10) << scaled_jacobian_min_idx << " | " << std::setw(10)
            << scaled_jacobian_max << " | " << std::setw(10) << scaled_jacobian_max_idx << " | "
            << std::setw(4) << scaled_jacobian_average << " ± " << std::setw(4)
            << scaled_jacobian_standard << " |\n";

        // Edge Ratio行
        oss << "| Edge Ratio         | " << std::setw(10) << edge_ratio_min << " | "
            << std::setw(10) << edge_ratio_min_idx << " | " << std::setw(10) << edge_ratio_max
            << " | " << std::setw(10) << edge_ratio_max_idx << " | " << std::setw(4)
            << edge_ratio_average << " ± " << std::setw(4) << edge_ratio_standard << " |\n";

        // 表尾
        oss << "+---------------------+------------+------------+------------+------------+--------"
               "----+\n"
            << "| Variance (Jacobian): " << scaled_jacobian_variance
            << " | Variance (Edge): " << edge_ratio_variance << " |\n"
            << "+------------------------------------------------------------------------------+\n";

        return oss.str();
    }

    // tostring
    std::string ToString() const
    {
        std::ostringstream oss;

        // 表头分隔线
        oss << "+---------------------+------------+------------+------------+------------+--------"
               "--------+\n"
            // 表头标题
            << "| Metric              | Min        | Min Index  | Max        | Max Index  | "
               "Average        |\n"
            // 表头分隔线
            << "+---------------------+------------+------------+------------+------------+--------"
               "--------+\n";

        // 使用表格格式输出每个指标
        oss << "| " << std::left << std::setw(19) << "Aspect"
            << "| " << std::right << std::setw(10) << aspect_min << " | " << std::setw(10)
            << aspect_min_idx << " | " << std::setw(10) << aspect_max << " | " << std::setw(10)
            << aspect_max_idx << " | " << std::setw(12) << aspect_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Area"
            << "| " << std::right << std::setw(10) << area_min << " | " << std::setw(10)
            << area_min_idx << " | " << std::setw(10) << area_max << " | " << std::setw(10)
            << area_max_idx << " | " << std::setw(12) << area_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Min Angle"
            << "| " << std::right << std::setw(10) << angle_minimum_min << " | " << std::setw(10)
            << angle_minimum_min_idx << " | " << std::setw(10) << angle_minimum_max << " | "
            << std::setw(10) << angle_minimum_max_idx << " | " << std::setw(12)
            << angle_minimum_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Max Angle"
            << "| " << std::right << std::setw(10) << angle_maximum_min << " | " << std::setw(10)
            << angle_maximum_min_idx << " | " << std::setw(10) << angle_maximum_max << " | "
            << std::setw(10) << angle_maximum_max_idx << " | " << std::setw(12)
            << angle_maximum_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Condition"
            << "| " << std::right << std::setw(10) << condition_min << " | " << std::setw(10)
            << condition_min_idx << " | " << std::setw(10) << condition_max << " | "
            << std::setw(10) << condition_max_idx << " | " << std::setw(12) << condition_average
            << " |\n";

        oss << "| " << std::left << std::setw(19) << "Scaled Jacobian"
            << "| " << std::right << std::setw(10) << scaled_jacobian_min << " | " << std::setw(10)
            << scaled_jacobian_min_idx << " | " << std::setw(10) << scaled_jacobian_max << " | "
            << std::setw(10) << scaled_jacobian_max_idx << " | " << std::setw(12)
            << scaled_jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Shape"
            << "| " << std::right << std::setw(10) << shape_min << " | " << std::setw(10)
            << shape_min_idx << " | " << std::setw(10) << shape_max << " | " << std::setw(10)
            << shape_max_idx << " | " << std::setw(12) << shape_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Rel Size Squared"
            << "| " << std::right << std::setw(10) << relative_size_squared_min << " | "
            << std::setw(10) << relative_size_squared_min_idx << " | " << std::setw(10)
            << relative_size_squared_max << " | " << std::setw(10) << relative_size_squared_max_idx
            << " | " << std::setw(12) << relative_size_squared_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Shape And Size"
            << "| " << std::right << std::setw(10) << shape_and_size_min << " | " << std::setw(10)
            << shape_and_size_min_idx << " | " << std::setw(10) << shape_and_size_max << " | "
            << std::setw(10) << shape_and_size_max_idx << " | " << std::setw(12)
            << shape_and_size_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Distortion"
            << "| " << std::right << std::setw(10) << distortion_min << " | " << std::setw(10)
            << distortion_min_idx << " | " << std::setw(10) << distortion_max << " | "
            << std::setw(10) << distortion_max_idx << " | " << std::setw(12) << distortion_average
            << " |\n";

        oss << "| " << std::left << std::setw(19) << "Eqangle Skew"
            << "| " << std::right << std::setw(10) << eqangle_skew_min << " | " << std::setw(10)
            << eqangle_skew_min_idx << " | " << std::setw(10) << eqangle_skew_max << " | "
            << std::setw(10) << eqangle_skew_max_idx << " | " << std::setw(12)
            << eqangle_skew_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Radius Ratio"
            << "| " << std::right << std::setw(10) << radius_ratio_min << " | " << std::setw(10)
            << radius_ratio_min_idx << " | " << std::setw(10) << radius_ratio_max << " | "
            << std::setw(10) << radius_ratio_max_idx << " | " << std::setw(12)
            << radius_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Norm Inradius"
            << "| " << std::right << std::setw(10) << normalized_inradius_min << " | "
            << std::setw(10) << normalized_inradius_min_idx << " | " << std::setw(10)
            << normalized_inradius_max << " | " << std::setw(10) << normalized_inradius_max_idx
            << " | " << std::setw(12) << normalized_inradius_average << " |\n";

        oss << "| " << std::left << std::setw(19) << "Edge Ratio"
            << "| " << std::right << std::setw(10) << edge_ratio_min << " | " << std::setw(10)
            << edge_ratio_min_idx << " | " << std::setw(10) << edge_ratio_max << " | "
            << std::setw(10) << edge_ratio_max_idx << " | " << std::setw(12) << edge_ratio_average
            << " |\n";

        // 表尾分隔线
        oss << "+---------------------+------------+------------+------------+------------+--------"
               "--------+\n";

        return oss.str();
    }
};

// tetra
struct TetMetricAll {
    DEFINE_BASIC_METRIC(aspect_beta)
    DEFINE_BASIC_METRIC(aspect_gamma)
    DEFINE_BASIC_METRIC(volume)
    DEFINE_BASIC_METRIC(condition)
    DEFINE_BASIC_METRIC(jacobian)
    DEFINE_EXTENDED_METRIC(scaled_jacobian)
    DEFINE_BASIC_METRIC(shape)
    DEFINE_BASIC_METRIC(relative_size_squared)
    DEFINE_BASIC_METRIC(shape_and_size)
    DEFINE_BASIC_METRIC(distortion)
    DEFINE_EXTENDED_METRIC(edge_ratio)

    // 二面角指标
    DEFINE_SPECIAL_METRIC(minimum_dihedral, -1)
    DEFINE_SPECIAL_METRIC(maximum_dihedral, -1)
    int dihedral_num = -1;

    // 其他特殊指标
    DEFINE_RANGE_METRIC(eqangle_skew)
    DEFINE_BASIC_METRIC(inradius)
    DEFINE_BASIC_METRIC(radius_ratio)
    DEFINE_BASIC_METRIC(collapse_ratio)
    DEFINE_BASIC_METRIC(mean_ratio)
    DEFINE_BASIC_METRIC(normalized_inradius)
    DEFINE_BASIC_METRIC(equivolume_skew)

    // 特殊标志
    bool negativeVolume = false;

    // 其他指标
    DEFINE_BASIC_METRIC(squish_index)

    TetMetricAll()
    {
        eqangle_skew_average = 0;
        eqangle_skew_min = std::numeric_limits<double>::max();
        eqangle_skew_min_idx = -1;
        eqangle_skew_max = std::numeric_limits<double>::min();
        eqangle_skew_max_idx = -1;
    }

    void SaveSomeMetricsToCsv(const std::string &filename) const
    {
        std::ofstream outfile(filename);
        if (!outfile.is_open()) {
            throw std::runtime_error("can not open file: " + filename);
        }

        // 写入CSV头（如需）
        outfile
            << "timestamp,jac_min,jac_min_idx,jac_max,jac_max_idx,jac_avg,jac_std,jac_var,"
            << "ratio_min,ratio_min_idx,ratio_max,ratio_max_idx,ratio_avg,ratio_std,ratio_var\n";

        // 获取当前时间戳
        std::time_t now = std::time(nullptr);
        outfile << std::put_time(std::localtime(&now), "%Y-%m-%d %H:%M:%S") << ",";

        // 写入指标数据（单行CSV格式）
        outfile << std::fixed << std::setprecision(6) << scaled_jacobian_min << ","
                << scaled_jacobian_min_idx << "," << scaled_jacobian_max << ","
                << scaled_jacobian_max_idx << "," << scaled_jacobian_average << ","
                << scaled_jacobian_standard << "," << scaled_jacobian_variance << ","

                << edge_ratio_min << "," << edge_ratio_min_idx << "," << edge_ratio_max << ","
                << edge_ratio_max_idx << "," << edge_ratio_average << "," << edge_ratio_standard
                << "," << edge_ratio_variance;
    }

    // TODO: delete
    std::string SomeMetric() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+---------------------+------------+------------+------------+------------+--------"
               "----+\n"
            << "| Metric              | Min        | Min Index  | Max        | Max Index  | Avg ± "
               "Std  |\n"
            << "+---------------------+------------+------------+------------+------------+--------"
               "----+\n";

        // Scaled Jacobian行
        oss << "| Scaled Jacobian     | " << std::setw(10) << scaled_jacobian_min << " | "
            << std::setw(10) << scaled_jacobian_min_idx << " | " << std::setw(10)
            << scaled_jacobian_max << " | " << std::setw(10) << scaled_jacobian_max_idx << " | "
            << std::setw(4) << scaled_jacobian_average << " ± " << std::setw(4)
            << scaled_jacobian_standard << " |\n";

        // Edge Ratio行
        oss << "| Edge Ratio         | " << std::setw(10) << edge_ratio_min << " | "
            << std::setw(10) << edge_ratio_min_idx << " | " << std::setw(10) << edge_ratio_max
            << " | " << std::setw(10) << edge_ratio_max_idx << " | " << std::setw(4)
            << edge_ratio_average << " ± " << std::setw(4) << edge_ratio_standard << " |\n";

        // 表尾
        oss << "+---------------------+------------+------------+------------+------------+--------"
               "----+\n"
            << "| Variance (Jacobian): " << scaled_jacobian_variance
            << " | Variance (Edge): " << edge_ratio_variance << " |\n"
            << "+------------------------------------------------------------------------------+\n";

        return oss.str();
    }

    std::string ToString() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+-------------------------+------------+------------+------------+------------+----"
               "------------+\n"
            << "| Metric                  | Min        | Min Index  | Max        | Max Index  | "
               "Average        |\n"
            << "+-------------------------+------------+------------+------------+------------+----"
               "------------+\n";

        // 各项指标数据行
        oss << "| " << std::left << std::setw(23) << "Aspect Beta"
            << "| " << std::right << std::setw(10) << aspect_beta_min << " | " << std::setw(10)
            << aspect_beta_min_idx << " | " << std::setw(10) << aspect_beta_max << " | "
            << std::setw(10) << aspect_beta_max_idx << " | " << std::setw(12) << aspect_beta_average
            << " |\n";

        oss << "| " << std::left << std::setw(23) << "Aspect Gamma"
            << "| " << std::right << std::setw(10) << aspect_gamma_min << " | " << std::setw(10)
            << aspect_gamma_min_idx << " | " << std::setw(10) << aspect_gamma_max << " | "
            << std::setw(10) << aspect_gamma_max_idx << " | " << std::setw(12)
            << aspect_gamma_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Volume"
            << "| " << std::right << std::setw(10) << volume_min << " | " << std::setw(10)
            << volume_min_idx << " | " << std::setw(10) << volume_max << " | " << std::setw(10)
            << volume_max_idx << " | " << std::setw(12) << volume_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Condition"
            << "| " << std::right << std::setw(10) << condition_min << " | " << std::setw(10)
            << condition_min_idx << " | " << std::setw(10) << condition_max << " | "
            << std::setw(10) << condition_max_idx << " | " << std::setw(12) << condition_average
            << " |\n";

        oss << "| " << std::left << std::setw(23) << "Jacobian"
            << "| " << std::right << std::setw(10) << jacobian_min << " | " << std::setw(10)
            << jacobian_min_idx << " | " << std::setw(10) << jacobian_max << " | " << std::setw(10)
            << jacobian_max_idx << " | " << std::setw(12) << jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Scaled Jacobian"
            << "| " << std::right << std::setw(10) << scaled_jacobian_min << " | " << std::setw(10)
            << scaled_jacobian_min_idx << " | " << std::setw(10) << scaled_jacobian_max << " | "
            << std::setw(10) << scaled_jacobian_max_idx << " | " << std::setw(12)
            << scaled_jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Shape"
            << "| " << std::right << std::setw(10) << shape_min << " | " << std::setw(10)
            << shape_min_idx << " | " << std::setw(10) << shape_max << " | " << std::setw(10)
            << shape_max_idx << " | " << std::setw(12) << shape_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Rel Size Squared"
            << "| " << std::right << std::setw(10) << relative_size_squared_min << " | "
            << std::setw(10) << relative_size_squared_min_idx << " | " << std::setw(10)
            << relative_size_squared_max << " | " << std::setw(10) << relative_size_squared_max_idx
            << " | " << std::setw(12) << relative_size_squared_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Shape and Size"
            << "| " << std::right << std::setw(10) << shape_and_size_min << " | " << std::setw(10)
            << shape_and_size_min_idx << " | " << std::setw(10) << shape_and_size_max << " | "
            << std::setw(10) << shape_and_size_max_idx << " | " << std::setw(12)
            << shape_and_size_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Distortion"
            << "| " << std::right << std::setw(10) << distortion_min << " | " << std::setw(10)
            << distortion_min_idx << " | " << std::setw(10) << distortion_max << " | "
            << std::setw(10) << distortion_max_idx << " | " << std::setw(12) << distortion_average
            << " |\n";

        oss << "| " << std::left << std::setw(23) << "Edge Ratio"
            << "| " << std::right << std::setw(10) << edge_ratio_min << " | " << std::setw(10)
            << edge_ratio_min_idx << " | " << std::setw(10) << edge_ratio_max << " | "
            << std::setw(10) << edge_ratio_max_idx << " | " << std::setw(12) << edge_ratio_average
            << " |\n";

        oss << "| " << std::left << std::setw(23) << "Min Dihedral"
            << "| " << std::right << std::setw(10) << minimum_dihedral_min << " | " << std::setw(10)
            << minimum_dihedral_min_idx << " | " << std::setw(10) << minimum_dihedral_max << " | "
            << std::setw(10) << minimum_dihedral_max_idx << " | " << std::setw(12)
            << minimum_dihedral_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Max Dihedral"
            << "| " << std::right << std::setw(10) << maximum_dihedral_min << " | " << std::setw(10)
            << maximum_dihedral_min_idx << " | " << std::setw(10) << maximum_dihedral_max << " | "
            << std::setw(10) << maximum_dihedral_max_idx << " | " << std::setw(12)
            << maximum_dihedral_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Eqangle Skew"
            << "| " << std::right << std::setw(10) << eqangle_skew_min << " | " << std::setw(10)
            << eqangle_skew_min_idx << " | " << std::setw(10) << eqangle_skew_max << " | "
            << std::setw(10) << eqangle_skew_max_idx << " | " << std::setw(12)
            << eqangle_skew_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Inradius"
            << "| " << std::right << std::setw(10) << inradius_min << " | " << std::setw(10)
            << inradius_min_idx << " | " << std::setw(10) << inradius_max << " | " << std::setw(10)
            << inradius_max_idx << " | " << std::setw(12) << inradius_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Radius Ratio"
            << "| " << std::right << std::setw(10) << radius_ratio_min << " | " << std::setw(10)
            << radius_ratio_min_idx << " | " << std::setw(10) << radius_ratio_max << " | "
            << std::setw(10) << radius_ratio_max_idx << " | " << std::setw(12)
            << radius_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Collapse Ratio"
            << "| " << std::right << std::setw(10) << collapse_ratio_min << " | " << std::setw(10)
            << collapse_ratio_min_idx << " | " << std::setw(10) << collapse_ratio_max << " | "
            << std::setw(10) << collapse_ratio_max_idx << " | " << std::setw(12)
            << collapse_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Mean Ratio"
            << "| " << std::right << std::setw(10) << mean_ratio_min << " | " << std::setw(10)
            << mean_ratio_min_idx << " | " << std::setw(10) << mean_ratio_max << " | "
            << std::setw(10) << mean_ratio_max_idx << " | " << std::setw(12) << mean_ratio_average
            << " |\n";

        oss << "| " << std::left << std::setw(23) << "Norm Inradius"
            << "| " << std::right << std::setw(10) << normalized_inradius_min << " | "
            << std::setw(10) << normalized_inradius_min_idx << " | " << std::setw(10)
            << normalized_inradius_max << " | " << std::setw(10) << normalized_inradius_max_idx
            << " | " << std::setw(12) << normalized_inradius_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Equivolume Skew"
            << "| " << std::right << std::setw(10) << equivolume_skew_min << " | " << std::setw(10)
            << equivolume_skew_min_idx << " | " << std::setw(10) << equivolume_skew_max << " | "
            << std::setw(10) << equivolume_skew_max_idx << " | " << std::setw(12)
            << equivolume_skew_average << " |\n";

        oss << "| " << std::left << std::setw(23) << "Squish Index"
            << "| " << std::right << std::setw(10) << squish_index_min << " | " << std::setw(10)
            << squish_index_min_idx << " | " << std::setw(10) << squish_index_max << " | "
            << std::setw(10) << squish_index_max_idx << " | " << std::setw(12)
            << squish_index_average << " |\n";

        // 表尾
        oss << "+-------------------------+------------+------------+------------+------------+----"
               "------------+\n";

        return oss.str();
    }
};

// quad
struct QuadMetricAll {
    /* added by aSong. Use verdict v1.4.2 */
    DEFINE_BASIC_METRIC(edge_ratio)
    DEFINE_BASIC_METRIC(maximum_edge_ratio)

    DEFINE_BASIC_METRIC(aspect_ratio)
    DEFINE_BASIC_METRIC(radius_ratio)
    DEFINE_BASIC_METRIC(med_aspect_frobenius)
    DEFINE_BASIC_METRIC(maximum_aspect_frobenius)

    DEFINE_BASIC_METRIC(skew)
    DEFINE_BASIC_METRIC(taper)
    DEFINE_BASIC_METRIC(warpage)

    DEFINE_BASIC_METRIC(area)
    DEFINE_BASIC_METRIC(stretch)

    DEFINE_ANGLE_METRIC(minimum_angle)
    DEFINE_BASIC_METRIC(maximum_angle)

    DEFINE_BASIC_METRIC(oddy)
    DEFINE_BASIC_METRIC(condition)

    DEFINE_BASIC_METRIC(jacobian)
    DEFINE_BASIC_METRIC(scaled_jacobian)

    DEFINE_BASIC_METRIC(shear)

    DEFINE_BASIC_METRIC(shape)
    DEFINE_BASIC_METRIC(relative_size_squared)
    DEFINE_BASIC_METRIC(shape_and_size)
    DEFINE_BASIC_METRIC(shear_and_size)

    DEFINE_BASIC_METRIC(distortion)

    QuadMetricAll()
    {
        skew_average = 0;
        skew_min = std::numeric_limits<double>::max();
        skew_min_idx = -1;
        skew_max = std::numeric_limits<double>::min();
        skew_min_idx = -1;
    }

    std::string ToString() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+---------------------------+------------+------------+------------+------------+--"
               "--------------+\n"
            << "| Metric                    | Min        | Min Index  | Max        | Max Index  | "
               "Average        |\n"
            << "+---------------------------+------------+------------+------------+------------+--"
               "--------------+\n";

        // 各项指标数据行
        oss << "| " << std::left << std::setw(25) << "Edge Ratio"
            << "| " << std::right << std::setw(10) << edge_ratio_min << " | " << std::setw(10)
            << edge_ratio_min_idx << " | " << std::setw(10) << edge_ratio_max << " | "
            << std::setw(10) << edge_ratio_max_idx << " | " << std::setw(12) << edge_ratio_average
            << " |\n";

        oss << "| " << std::left << std::setw(25) << "Max Edge Ratio"
            << "| " << std::right << std::setw(10) << maximum_edge_ratio_min << " | " << std::setw(10)
            << maximum_edge_ratio_min_idx << " | " << std::setw(10) << maximum_edge_ratio_max << " | "
            << std::setw(10) << maximum_edge_ratio_max_idx << " | " << std::setw(12)
            << maximum_edge_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Aspect Ratio"
            << "| " << std::right << std::setw(10) << aspect_ratio_min << " | " << std::setw(10)
            << aspect_ratio_min_idx << " | " << std::setw(10) << aspect_ratio_max << " | "
            << std::setw(10) << aspect_ratio_max_idx << " | " << std::setw(12)
            << aspect_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Radius Ratio"
            << "| " << std::right << std::setw(10) << radius_ratio_min << " | " << std::setw(10)
            << radius_ratio_min_idx << " | " << std::setw(10) << radius_ratio_max << " | "
            << std::setw(10) << radius_ratio_max_idx << " | " << std::setw(12)
            << radius_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Med Aspect Frobenius"
            << "| " << std::right << std::setw(10) << med_aspect_frobenius_min << " | "
            << std::setw(10) << med_aspect_frobenius_min_idx << " | " << std::setw(10)
            << med_aspect_frobenius_max << " | " << std::setw(10) << med_aspect_frobenius_max_idx
            << " | " << std::setw(12) << med_aspect_frobenius_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Max Aspect Frobenius"
            << "| " << std::right << std::setw(10) << maximum_aspect_frobenius_min << " | "
            << std::setw(10) << maximum_aspect_frobenius_min_idx << " | " << std::setw(10)
            << maximum_aspect_frobenius_max << " | " << std::setw(10) << maximum_aspect_frobenius_max_idx
            << " | " << std::setw(12) << maximum_aspect_frobenius_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Skew"
            << "| " << std::right << std::setw(10) << skew_min << " | " << std::setw(10)
            << skew_min_idx << " | " << std::setw(10) << skew_max << " | " << std::setw(10)
            << skew_max_idx << " | " << std::setw(12) << skew_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Taper"
            << "| " << std::right << std::setw(10) << taper_min << " | " << std::setw(10)
            << taper_min_idx << " | " << std::setw(10) << taper_max << " | " << std::setw(10)
            << taper_max_idx << " | " << std::setw(12) << taper_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Warpage"
            << "| " << std::right << std::setw(10) << warpage_min << " | " << std::setw(10)
            << warpage_min_idx << " | " << std::setw(10) << warpage_max << " | " << std::setw(10)
            << warpage_max_idx << " | " << std::setw(12) << warpage_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Area"
            << "| " << std::right << std::setw(10) << area_min << " | " << std::setw(10)
            << area_min_idx << " | " << std::setw(10) << area_max << " | " << std::setw(10)
            << area_max_idx << " | " << std::setw(12) << area_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Stretch"
            << "| " << std::right << std::setw(10) << stretch_min << " | " << std::setw(10)
            << stretch_min_idx << " | " << std::setw(10) << stretch_max << " | " << std::setw(10)
            << stretch_max_idx << " | " << std::setw(12) << stretch_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Minimum Angle"
            << "| " << std::right << std::setw(10) << minimum_angle_min << " | " << std::setw(10)
            << minimum_angle_min_idx << " | " << std::setw(10) << minimum_angle_max << " | "
            << std::setw(10) << minimum_angle_max_idx << " | " << std::setw(12)
            << minimum_angle_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Maximum Angle"
            << "| " << std::right << std::setw(10) << maximum_angle_min << " | " << std::setw(10)
            << maximum_angle_min_idx << " | " << std::setw(10) << maximum_angle_max << " | "
            << std::setw(10) << maximum_angle_max_idx << " | " << std::setw(12)
            << maximum_angle_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Oddy"
            << "| " << std::right << std::setw(10) << oddy_min << " | " << std::setw(10)
            << oddy_min_idx << " | " << std::setw(10) << oddy_max << " | " << std::setw(10)
            << oddy_max_idx << " | " << std::setw(12) << oddy_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Condition"
            << "| " << std::right << std::setw(10) << condition_min << " | " << std::setw(10)
            << condition_min_idx << " | " << std::setw(10) << condition_max << " | "
            << std::setw(10) << condition_max_idx << " | " << std::setw(12) << condition_average
            << " |\n";

        oss << "| " << std::left << std::setw(25) << "Jacobian"
            << "| " << std::right << std::setw(10) << jacobian_min << " | " << std::setw(10)
            << jacobian_min_idx << " | " << std::setw(10) << jacobian_max << " | " << std::setw(10)
            << jacobian_max_idx << " | " << std::setw(12) << jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Scaled Jacobian"
            << "| " << std::right << std::setw(10) << scaled_jacobian_min << " | " << std::setw(10)
            << scaled_jacobian_min_idx << " | " << std::setw(10) << scaled_jacobian_max << " | "
            << std::setw(10) << scaled_jacobian_max_idx << " | " << std::setw(12)
            << scaled_jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Shear"
            << "| " << std::right << std::setw(10) << shear_min << " | " << std::setw(10)
            << shear_min_idx << " | " << std::setw(10) << shear_max << " | " << std::setw(10)
            << shear_max_idx << " | " << std::setw(12) << shear_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Shape"
            << "| " << std::right << std::setw(10) << shape_min << " | " << std::setw(10)
            << shape_min_idx << " | " << std::setw(10) << shape_max << " | " << std::setw(10)
            << shape_max_idx << " | " << std::setw(12) << shape_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Rel Size Squared"
            << "| " << std::right << std::setw(10) << relative_size_squared_min << " | "
            << std::setw(10) << relative_size_squared_min_idx << " | " << std::setw(10)
            << relative_size_squared_max << " | " << std::setw(10) << relative_size_squared_max_idx
            << " | " << std::setw(12) << relative_size_squared_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Shape and Size"
            << "| " << std::right << std::setw(10) << shape_and_size_min << " | " << std::setw(10)
            << shape_and_size_min_idx << " | " << std::setw(10) << shape_and_size_max << " | "
            << std::setw(10) << shape_and_size_max_idx << " | " << std::setw(12)
            << shape_and_size_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Shear and Size"
            << "| " << std::right << std::setw(10) << shear_and_size_min << " | " << std::setw(10)
            << shear_and_size_min_idx << " | " << std::setw(10) << shear_and_size_max << " | "
            << std::setw(10) << shear_and_size_max_idx << " | " << std::setw(12)
            << shear_and_size_average << " |\n";

        oss << "| " << std::left << std::setw(25) << "Distortion"
            << "| " << std::right << std::setw(10) << distortion_min << " | " << std::setw(10)
            << distortion_min_idx << " | " << std::setw(10) << distortion_max << " | "
            << std::setw(10) << distortion_max_idx << " | " << std::setw(12) << distortion_average
            << " |\n";

        // 表尾
        oss << "+---------------------------+------------+------------+------------+------------+--"
               "--------------+\n";

        return oss.str();
    }
};

// hexa
struct HexMetricAll {

    DEFINE_BASIC_METRIC(volume)

    DEFINE_BASIC_METRIC(edge_ratio)
    DEFINE_BASIC_METRIC(maximum_edge_ratio)
    DEFINE_BASIC_METRIC(diagonal)
    DEFINE_BASIC_METRIC(dimension)

    DEFINE_BASIC_METRIC(skew)
    DEFINE_BASIC_METRIC(taper)
    DEFINE_BASIC_METRIC(stretch)

    DEFINE_SPECIAL_METRIC(timestep, 0)

    DEFINE_BASIC_METRIC(oddy)
    DEFINE_BASIC_METRIC(med_aspect_frobenius)
    DEFINE_BASIC_METRIC(condition)

    DEFINE_BASIC_METRIC(jacobian)
    DEFINE_BASIC_METRIC(scaled_jacobian)
    DEFINE_BASIC_METRIC(nodal_jacobian_ratio)

    DEFINE_BASIC_METRIC(shear)
    DEFINE_BASIC_METRIC(shape)
    DEFINE_BASIC_METRIC(relative_size_squared)
    DEFINE_BASIC_METRIC(shape_and_size)
    DEFINE_BASIC_METRIC(shear_and_size)

    DEFINE_BASIC_METRIC(distortion)
    DEFINE_BASIC_METRIC(equiangle_skew)

    HexMetricAll()
    {
        equiangle_skew_average = 0;
        equiangle_skew_min = std::numeric_limits<double>::max();
        equiangle_skew_min_idx = -1;
        equiangle_skew_max = std::numeric_limits<double>::min();
        equiangle_skew_max_idx = -1;
    }

    std::string ToString() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n"
            << "| Metric                       | Min        | Min Index  | Max        | Max Index  "
               "| Average        |\n"
            << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        // 各项指标数据行
        oss << "| " << std::left << std::setw(30) << "Volume"
            << "| " << std::right << std::setw(10) << volume_min << " | " << std::setw(10)
            << volume_min_idx << " | " << std::setw(10) << volume_max << " | " << std::setw(10)
            << volume_max_idx << " | " << std::setw(12) << volume_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Edge Ratio"
            << "| " << std::right << std::setw(10) << edge_ratio_min << " | " << std::setw(10)
            << edge_ratio_min_idx << " | " << std::setw(10) << edge_ratio_max << " | "
            << std::setw(10) << edge_ratio_max_idx << " | " << std::setw(12) << edge_ratio_average
            << " |\n";

        oss << "| " << std::left << std::setw(30) << "Max Edge Ratio"
            << "| " << std::right << std::setw(10) << maximum_edge_ratio_min << " | "
            << std::setw(10) << maximum_edge_ratio_min_idx << " | " << std::setw(10)
            << maximum_edge_ratio_max << " | " << std::setw(10) << maximum_edge_ratio_max_idx
            << " | " << std::setw(12) << maximum_edge_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Skew"
            << "| " << std::right << std::setw(10) << skew_min << " | " << std::setw(10)
            << skew_min_idx << " | " << std::setw(10) << skew_max << " | " << std::setw(10)
            << skew_max_idx << " | " << std::setw(12) << skew_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Taper"
            << "| " << std::right << std::setw(10) << taper_min << " | " << std::setw(10)
            << taper_min_idx << " | " << std::setw(10) << taper_max << " | " << std::setw(10)
            << taper_max_idx << " | " << std::setw(12) << taper_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Stretch"
            << "| " << std::right << std::setw(10) << stretch_min << " | " << std::setw(10)
            << stretch_min_idx << " | " << std::setw(10) << stretch_max << " | " << std::setw(10)
            << stretch_max_idx << " | " << std::setw(12) << stretch_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Diagonal"
            << "| " << std::right << std::setw(10) << diagonal_min << " | " << std::setw(10)
            << diagonal_min_idx << " | " << std::setw(10) << diagonal_max << " | " << std::setw(10)
            << diagonal_max_idx << " | " << std::setw(12) << diagonal_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Dimension"
            << "| " << std::right << std::setw(10) << dimension_min << " | " << std::setw(10)
            << dimension_min_idx << " | " << std::setw(10) << dimension_max << " | "
            << std::setw(10) << dimension_max_idx << " | " << std::setw(12) << dimension_average
            << " |\n";

        oss << "| " << std::left << std::setw(30) << "Timestep"
            << "| " << std::right << std::setw(10) << timestep_min << " | " << std::setw(10)
            << timestep_min_idx << " | " << std::setw(10) << timestep_max << " | " << std::setw(10)
            << timestep_max_idx << " | " << std::setw(12) << timestep_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Oddy"
            << "| " << std::right << std::setw(10) << oddy_min << " | " << std::setw(10)
            << oddy_min_idx << " | " << std::setw(10) << oddy_max << " | " << std::setw(10)
            << oddy_max_idx << " | " << std::setw(12) << oddy_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Med Aspect Frobenius"
            << "| " << std::right << std::setw(10) << med_aspect_frobenius_min << " | "
            << std::setw(10) << med_aspect_frobenius_min_idx << " | " << std::setw(10)
            << med_aspect_frobenius_max << " | " << std::setw(10) << med_aspect_frobenius_max_idx
            << " | " << std::setw(12) << med_aspect_frobenius_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Condition"
            << "| " << std::right << std::setw(10) << condition_min << " | " << std::setw(10)
            << condition_min_idx << " | " << std::setw(10) << condition_max << " | "
            << std::setw(10) << condition_max_idx << " | " << std::setw(12) << condition_average
            << " |\n";

        oss << "| " << std::left << std::setw(30) << "Jacobian"
            << "| " << std::right << std::setw(10) << jacobian_min << " | " << std::setw(10)
            << jacobian_min_idx << " | " << std::setw(10) << jacobian_max << " | " << std::setw(10)
            << jacobian_max_idx << " | " << std::setw(12) << jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Scaled Jacobian"
            << "| " << std::right << std::setw(10) << scaled_jacobian_min << " | " << std::setw(10)
            << scaled_jacobian_min_idx << " | " << std::setw(10) << scaled_jacobian_max << " | "
            << std::setw(10) << scaled_jacobian_max_idx << " | " << std::setw(12)
            << scaled_jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Nodal Jacobian Ratio"
            << "| " << std::right << std::setw(10) << nodal_jacobian_ratio_min << " | "
            << std::setw(10) << nodal_jacobian_ratio_min_idx << " | " << std::setw(10)
            << nodal_jacobian_ratio_max << " | " << std::setw(10) << nodal_jacobian_ratio_max_idx
            << " | " << std::setw(12) << nodal_jacobian_ratio_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Shear"
            << "| " << std::right << std::setw(10) << shear_min << " | " << std::setw(10)
            << shear_min_idx << " | " << std::setw(10) << shear_max << " | " << std::setw(10)
            << shear_max_idx << " | " << std::setw(12) << shear_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Shape"
            << "| " << std::right << std::setw(10) << shape_min << " | " << std::setw(10)
            << shape_min_idx << " | " << std::setw(10) << shape_max << " | " << std::setw(10)
            << shape_max_idx << " | " << std::setw(12) << shape_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Relative Size Squared"
            << "| " << std::right << std::setw(10) << relative_size_squared_min << " | "
            << std::setw(10) << relative_size_squared_min_idx << " | " << std::setw(10)
            << relative_size_squared_max << " | " << std::setw(10) << relative_size_squared_max_idx
            << " | " << std::setw(12) << relative_size_squared_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Shape and Size"
            << "| " << std::right << std::setw(10) << shape_and_size_min << " | " << std::setw(10)
            << shape_and_size_min_idx << " | " << std::setw(10) << shape_and_size_max << " | "
            << std::setw(10) << shape_and_size_max_idx << " | " << std::setw(12)
            << shape_and_size_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Shear and Size"
            << "| " << std::right << std::setw(10) << shear_and_size_min << " | " << std::setw(10)
            << shear_and_size_min_idx << " | " << std::setw(10) << shear_and_size_max << " | "
            << std::setw(10) << shear_and_size_max_idx << " | " << std::setw(12)
            << shear_and_size_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Distortion"
            << "| " << std::right << std::setw(10) << distortion_min << " | " << std::setw(10)
            << distortion_min_idx << " | " << std::setw(10) << distortion_max << " | "
            << std::setw(10) << distortion_max_idx << " | " << std::setw(12) << distortion_average
            << " |\n";

        oss << "| " << std::left << std::setw(30) << "Equiangle Skew"
            << "| " << std::right << std::setw(10) << equiangle_skew_min << " | " << std::setw(10)
            << equiangle_skew_min_idx << " | " << std::setw(10) << equiangle_skew_max << " | "
            << std::setw(10) << equiangle_skew_max_idx << " | " << std::setw(12)
            << equiangle_skew_average << " |\n";

        // 表尾
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        return oss.str();
    }
};

// prism
struct PrismMetricAll {

    DEFINE_BASIC_METRIC(volume)

    DEFINE_RANGE_METRIC(eqangle_skew)
    DEFINE_SPECIAL_METRIC(centroid_skew, -1)

    DEFINE_BASIC_METRIC(edge_ratio)
    DEFINE_BASIC_METRIC(maximum_aspect_frobenius)
    DEFINE_BASIC_METRIC(mean_aspect_frobenius)
    DEFINE_RANGE_METRIC(jacobian)
    DEFINE_BASIC_METRIC(distortion)
    DEFINE_BASIC_METRIC(maximum_stretch)
    DEFINE_BASIC_METRIC(scaled_jacobian)
    DEFINE_BASIC_METRIC(shape)
    DEFINE_BASIC_METRIC(condition)

    bool negativeVolume = false;

    PrismMetricAll()
    {

        eqangle_skew_average = 0.0;
        eqangle_skew_min = std::numeric_limits<double>::max();
        eqangle_skew_min_idx = -1;
        eqangle_skew_max = std::numeric_limits<double>::min();
        eqangle_skew_max_idx = -1;
    }

    inline std::string ToString() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n"
            << "| Metric                       | Min        | Min Index  | Max        | Max Index  "
               "| Average        |\n"
            << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        // 各项指标数据行
        oss << "| " << std::left << std::setw(30) << "Volume"
            << "| " << std::right << std::setw(10) << volume_min << " | " << std::setw(10)
            << volume_min_idx << " | " << std::setw(10) << volume_max << " | " << std::setw(10)
            << volume_max_idx << " | " << std::setw(12) << volume_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Equiangle Skew"
            << "| " << std::right << std::setw(10) << eqangle_skew_min << " | " << std::setw(10)
            << eqangle_skew_min_idx << " | " << std::setw(10) << eqangle_skew_max << " | "
            << std::setw(10) << eqangle_skew_max_idx << " | " << std::setw(12)
            << eqangle_skew_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Centroid Skew"
            << "| " << std::right << std::setw(10) << centroid_skew_min << " | " << std::setw(10)
            << centroid_skew_min_idx << " | " << std::setw(10) << centroid_skew_max << " | "
            << std::setw(10) << centroid_skew_max_idx << " | " << std::setw(12)
            << centroid_skew_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Edge Ratio"
            << "| " << std::right << std::setw(10) << edge_ratio_min << " | " << std::setw(10)
            << edge_ratio_min_idx << " | " << std::setw(10) << edge_ratio_max << " | "
            << std::setw(10) << edge_ratio_max_idx << " | " << std::setw(12) << edge_ratio_average
            << " |\n";

        oss << "| " << std::left << std::setw(30) << "Max Aspect Frobenius"
            << "| " << std::right << std::setw(10) << maximum_aspect_frobenius_min << " | "
            << std::setw(10) << maximum_aspect_frobenius_min_idx << " | " << std::setw(10)
            << maximum_aspect_frobenius_max << " | " << std::setw(10)
            << maximum_aspect_frobenius_max_idx << " | " << std::setw(12)
            << maximum_aspect_frobenius_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Mean Aspect Frobenius"
            << "| " << std::right << std::setw(10) << mean_aspect_frobenius_min << " | "
            << std::setw(10) << mean_aspect_frobenius_min_idx << " | " << std::setw(10)
            << mean_aspect_frobenius_max << " | " << std::setw(10) << mean_aspect_frobenius_max_idx
            << " | " << std::setw(12) << mean_aspect_frobenius_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Jacobian"
            << "| " << std::right << std::setw(10) << jacobian_min << " | " << std::setw(10)
            << jacobian_min_idx << " | " << std::setw(10) << jacobian_max << " | " << std::setw(10)
            << jacobian_max_idx << " | " << std::setw(12) << jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Distortion"
            << "| " << std::right << std::setw(10) << distortion_min << " | " << std::setw(10)
            << distortion_min_idx << " | " << std::setw(10) << distortion_max << " | "
            << std::setw(10) << distortion_max_idx << " | " << std::setw(12) << distortion_average
            << " |\n";

        oss << "| " << std::left << std::setw(30) << "Max Stretch"
            << "| " << std::right << std::setw(10) << maximum_stretch_min << " | " << std::setw(10)
            << maximum_stretch_min_idx << " | " << std::setw(10) << maximum_stretch_max << " | "
            << std::setw(10) << maximum_stretch_max_idx << " | " << std::setw(12)
            << maximum_stretch_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Scaled Jacobian"
            << "| " << std::right << std::setw(10) << scaled_jacobian_min << " | " << std::setw(10)
            << scaled_jacobian_min_idx << " | " << std::setw(10) << scaled_jacobian_max << " | "
            << std::setw(10) << scaled_jacobian_max_idx << " | " << std::setw(12)
            << scaled_jacobian_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Shape"
            << "| " << std::right << std::setw(10) << shape_min << " | " << std::setw(10)
            << shape_min_idx << " | " << std::setw(10) << shape_max << " | " << std::setw(10)
            << shape_max_idx << " | " << std::setw(12) << shape_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Condition"
            << "| " << std::right << std::setw(10) << condition_min << " | " << std::setw(10)
            << condition_min_idx << " | " << std::setw(10) << condition_max << " | "
            << std::setw(10) << condition_max_idx << " | " << std::setw(12) << condition_average
            << " |\n";

        // 表尾
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        return oss.str();
    }
};

// pyra
struct PyramidMetricAll {
    DEFINE_BASIC_METRIC(volume)

    DEFINE_RANGE_METRIC(eqangle_skew)
    DEFINE_SPECIAL_METRIC(centroid_skew, -1)

    DEFINE_BASIC_METRIC(jacobian)
    DEFINE_BASIC_METRIC(scaled_jacobian)
    DEFINE_BASIC_METRIC(shape)

    bool negativeVolume = false;

    PyramidMetricAll()
    {
        eqangle_skew_min = std::numeric_limits<double>::max();
        eqangle_skew_min_idx = -1;
        eqangle_skew_max = std::numeric_limits<double>::min();
        eqangle_skew_max_idx = -1;
    }

    std::string ToString() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n"
            << "| Metric                       | Min        | Min Index  | Max        | Max Index  "
               "| Average        |\n"
            << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        // 各项指标数据行
        oss << "| " << std::left << std::setw(30) << "Volume"
            << "| " << std::right << std::setw(10) << volume_min << " | " << std::setw(10)
            << volume_min_idx << " | " << std::setw(10) << volume_max << " | " << std::setw(10)
            << volume_max_idx << " | " << std::setw(12) << volume_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Equiangle Skew"
            << "| " << std::right << std::setw(10) << eqangle_skew_min << " | " << std::setw(10)
            << eqangle_skew_min_idx << " | " << std::setw(10) << eqangle_skew_max << " | "
            << std::setw(10) << eqangle_skew_max_idx << " | " << std::setw(12)
            << eqangle_skew_average << " |\n";

        oss << "| " << std::left << std::setw(30) << "Centroid Skew"
            << "| " << std::right << std::setw(10) << centroid_skew_min << " | " << std::setw(10)
            << centroid_skew_min_idx << " | " << std::setw(10) << centroid_skew_max << " | "
            << std::setw(10) << centroid_skew_max_idx << " | " << std::setw(12)
            << centroid_skew_average << " |\n";

        // 表尾
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        return oss.str();
    }
};

/* added by aSong, verdict version v1.4.2 */
// knife
struct KnifeMetricAll {
    //
    double volume_min;
    double volume_max;
    double volume_average;
    double volume_min_idx;
    double volume_max_idx;

    std::string ToString() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n"
            << "| Metric                       | Min        | Min Index  | Max        | Max Index  "
               "| Average        |\n"
            << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        // 数据行
        oss << "| " << std::left << std::setw(30) << "Volume"
            << "| " << std::right << std::setw(10) << volume_min << " | " << std::setw(10)
            << volume_min_idx << " | " << std::setw(10) << volume_max << " | " << std::setw(10)
            << volume_max_idx << " | " << std::setw(12) << volume_average << " |\n";

        // 表尾
        oss << "+------------------------------+------------+------------+------------+------------"
               "+----------------+\n";

        return oss.str();
    }
};

struct MeshMetricResult {
    double min_value;
    double max_value;
    double ave_value;
    int min_index;
    int max_index;

    std::string ToString() const
    {
        std::ostringstream oss;

        // 表头
        oss << "+------------------+------------+------------+----------------+\n"
            << "| Mesh Quality     | Value      | Position   |                |\n"
            << "+------------------+------------+------------+----------------+\n";

        // 数据行
        oss << "| " << std::left << std::setw(16) << "Minimum"
            << "| " << std::right << std::setw(10) << min_value << " | " << std::setw(10)
            << min_index << " |                |\n";

        oss << "| " << std::left << std::setw(16) << "Maximum"
            << "| " << std::right << std::setw(10) << max_value << " | " << std::setw(10)
            << max_index << " |                |\n";

        oss << "| " << std::left << std::setw(16) << "Average"
            << "| " << std::right << std::setw(10) << ave_value << " | " << std::setw(10) << "-"
            << " |                |\n";

        // 表尾
        oss << "+------------------+------------+------------+----------------+\n";

        return oss.str();
    }
};

enum class SurfaceMeshQuality {
    TRI_ASPECT = 0,
    TRI_AREA,
    TRI_ANGLE,
    TRI_CONDITION,
    TRI_SCALED_JACOBIAN,
    TRI_SHAPE,
    TRI_RELATIVE_SIZE_SQUARED,
    TRI_SHAPE_AND_SIZE,
    TRI_DISTORTION,
    TRI_EDGE_RATIO,
    TRI_SIZE_CHANGE,
    TRI_EQUIANGLE_SKEWNESS,
    TRI_AREA_RATIO,

    //
    TRI_RADIUS_RATIO,
    TRI_NORMALIZED_INRADIUS,
    QUAD_EDGE_RATIO,
    QUAD_MAX_EDGE_RATIO,
    QUAD_ASPECT_RATIO,
    QUAD_RADIUS_RATIO,
    QUAD_MED_ASPECT_FROBENIUS,
    QUAD_MAX_ASPECT_FROBENIUS,
    QUAD_SKEW,
    QUAD_TAPER,
    QUAD_WARPAGE,
    QUAD_AREA,
    QUAD_STRETCH,
    QUAD_MINIMUM_ANGLE,
    QUAD_MAXIMUM_ANGLE,
    QUAD_ODDY,
    QUAD_CONDITION,
    QUAD_JACOBIAN,
    QUAD_SCALED_JACOBIAN,
    QUAD_SHEAR,
    QUAD_SHAPE,
    QUAD_RELATIVE_SIZE_SQUARED,
    QUAD_SHAPE_AND_SIZE,
    QUAD_SHEAR_AND_SIZE,
    QUAD_DISTORTION
};

enum class VolumeMeshQuality {
    TET_ASPECT_BETA,
    TET_ASPECT_GAMMA,
    TET_VOLUME,
    TET_CONDITION,
    TET_JACOBIAN,
    TET_SCALED_JACOBIAN,
    TET_SHAPE,
    TET_RELATIVE_SIZE,
    TET_SHAPE_AND_SIZE,
    TET_DISTORTION,
    TET_EDGE_RATIO,
    TET_MINIMUM_DIHEDRAL,
    TET_MAXIMUM_DIHEDRAL,
    TET_SIZE_CHANGE,
    TET_EQUIANGLE_SKEWNESS,
    HEX_VOLUME,
    PRISM_VOLUME,
    PRISM_EQUIANGLE_SKEWNESS,
    PRISM_CENTROID_SKEWNESS,
    PYRAMID_VOLUME,
    PYRAMID_EQUIANGLE_SKEWNESS,
    PYRAMID_CENTROID_SKEWNESS,
    VOLUME_RATIO, // I don't know what this represents at the moment.

    //
    TET_INRADIUS,
    TET_RADIUS_RATIO,
    TET_COLLAPSE_RATIO,
    TET_MEAN_RATIO,
    TET_NORMALIZED_INRADIUS,
    TET_EQUIVOLUME_SKEW,
    TET_SQUISH_INDEX,
    HEX_EDGE_RATIO,
    HEX_MAX_EDGE_RATIO,
    HEX_SKEW,
    HEX_TAPER,
    HEX_STRETCH,
    HEX_DIAGONAL,
    HEX_DIMENSION,
    HEX_TIMESTEP,
    HEX_ODDY,
    HEX_MED_ASPECT_FROBENIUS,
    HEX_CONDITION,
    HEX_JACOBIAN,
    HEX_SCALED_JACOBIAN,
    HEX_NODAL_JACOBIAN_RATIO,
    HEX_SHEAR,
    HEX_SHAPE,
    HEX_RELATIVE_SIZE_SQUARED,
    HEX_SHAPE_AND_SIZE,
    HEX_SHEAR_AND_SIZE,
    HEX_DISTORTION,
    HEX_EQUIANGLE_SKEW,
    PRISM_EDGE_RATIO,
    PRISM_MAX_ASPECT_FROBENIUS,
    PRISM_MEAN_ASPECT_FROBENIUS,
    PRISM_JACOBIAN,
    PRISM_DISTORTION,
    PRISM_MAX_STRETCH,
    PRISM_SCALED_JACOBIAN,
    PRISM_SHAPE,
    PRISM_CONDITION,
    PYRA_JACOBIAN,
    PYRA_SCALED_JACOBIAN,
    PYRA_SHAPE,
    KNIFE_VOLUME
};

// 综合质量
enum class IntegratedQuality {
    MINIMUM_ANGLE, // surface
    SKEWNESS       // volume
};

struct FeatureParam {
    double minimum_angle;
};

// add
class Tiger_API MeshMetric {
public:
    MeshMetric();
    ~MeshMetric();
    void connectivity_v();
    void connectivity_s();
    void CalculateSurfRatio();
    void CalculateVolumeRatio();
    void init(int npt, double **coord, GridCon *pGrid);
    void ShowMeshInfo(const char *casename);
    int CalculateVolumeMetric();
    int CalculateSurfMetric();

    /************************************************************************/
    /* add by zjj                                                           */
    /************************************************************************/
    void Write_SurfMetric(const char *fname);
    void Write_SurfMetricPercent(const char *fname);
    void Write_SurfMetricPlt(const char *fname); /* ֻ֧������Ϊpls�ļ� */
    void Write_VolumeMetric(const char *fname);
    void Write_VolumeMetricPercent(const char *fname);

    /* added by BHWang */
    int Write_EqangleSkewnessRange(const char *fname);

    // calculate mesh metric use verdict 1.4.2
    int CalculateSMetric(const TiGER::SurfaceMesh &);
    int CalculateVMetric(const TiGER::VolumeMesh &);

    friend void ConvertSurfaceMeshToGrid(const TiGER::SurfaceMesh &, MeshMetric &);
    friend void EvaluateSurfaceMeshQuality(const TiGER::SurfaceMesh &, MeshMetric &);
    friend void ConvertVolumeMeshToGrid(const TiGER::VolumeMesh &, MeshMetric &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &, MeshMetric &);
    friend void EvaluateSurfaceMeshQuality(const TiGER::SurfaceMesh &, const int, TriMetricAll &);
    friend void EvaluateSurfaceMeshQuality(const TiGER::SurfaceMesh &, const int, QuadMetricAll &);
    friend void EvaluateSurfaceMeshQuality(const TiGER::SurfaceMesh &,
                                           const SurfaceMeshQuality &,
                                           MeshMetric &);
    friend void EvaluateSurfaceMeshQuality(const std::string &, MeshMetric &);
    friend void ConvertVolumeMeshToGrid(const TiGER::VolumeMesh &, MeshMetric &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &, MeshMetric &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &, const int, TetMetricAll &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &, const int, PyramidMetricAll &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &, const int, PrismMetricAll &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &, const int, HexMetricAll &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &, const int, KnifeMetricAll &);
    friend void EvaluateVolumeMeshQuality(const TiGER::VolumeMesh &,
                                          const VolumeMeshQuality &,
                                          MeshMetric &);
    friend void EvaluateVolumeMeshQuality(const std::string &, MeshMetric &);

    MeshMetricResult const &GetMetric();
    TriMetricAll const *GetTriMetric() const;
    QuadMetricAll const *GetQuadMetric() const;
    TetMetricAll const *GetTetMetric() const;
    PrismMetricAll const *GetPrismMetric() const;
    PyramidMetricAll const *GetPyramidMetric() const;

private:
    void initSurfacePtr(const TiGER::SurfaceMesh &);
    void initVolumePtr(const TiGER::VolumeMesh &);
    void initGridPtr();

public:
    FeatureParam param = {55.0};

private:
    MeshMetricResult metricResult_;

    GridPnt *pGridpnt;
    GridCon *pGridcon;

    // verdict 1.0.1
    // TriMetricVals** pTriMetric;
    // QuadMetricVals** pQuadMetric;
    // TetMetricVals** pTetMetric;
    // PyramidMetricVals** pPyraMetric;
    // PrismMetricVals** pPrismMetric;
    // HexMetricVals** pHexMetric;

    TriMetricAll *pTriAll;
    QuadMetricAll *pQuadAll;
    TetMetricAll *pTetAll;
    PyramidMetricAll *pPyraAll;
    PrismMetricAll *pPrismAll;
    HexMetricAll *pHexAll;
    KnifeMetricAll *pKnifeAll;

    std::vector<std::pair<int, int>> adjancent_v;
    std::vector<std::pair<int, int>> adjancent_s;
};

int gridinfo(bool, char *filename, int &npt, int &nele, int &nbele);

int readgrid(bool,
             char *filename,
             int npt,
             int nele,
             int nbele,
             float **coord,
             int **ele,
             int **bele);

int setgrid(GridCon *, int nele, int nbele, int **ele, int **bele);

int readpl3(char *filename,
            int &npt,
            int &nele,
            int &nbele,
            double **coord,
            int **ele,
            int **bele,
            bool bin = false);

int readpl3_bin(char *filename,
                int &npt,
                int &nele,
                int &nbele,
                double **coord,
                int **ele,
                int **bele);

int readpl3_asci(char *filename,
                 int &npt,
                 int &nele,
                 int &nbele,
                 double **coord,
                 int **ele,
                 int **bele);

int readpls(const char *filename,
            int &npt,
            int &nele,
            int &nbele,
            double **coord,
            int **ele,
            int **bele);

/************************************************************************/
/* CGNS procession, add by BHWang                                       */
/************************************************************************/


/************************************************************************/
/* VTK procession, add by BHWang                                        */
/************************************************************************/

class PointInput {
public:
    int index;
    double coord[3];

public:
    PointInput()
    {
        coord[0] = 0;
        coord[1] = 0;
        coord[2] = 0;
        index = -1;
    }
};

class TriangleInput {
public:
    int points[3];
    bool valid;
    int attribute;

public:
    TriangleInput()
    {
        points[0] = -1;
        points[1] = -1;
        points[2] = -1;
        valid = true;
        attribute = -1;
    }
};

class ElementInput {
public:
    int point[8];
    int index;
    bool valid;
    int attribute;

public:
    ElementInput() {}
    void clear()
    {
        index = -1;
        valid = false;
        attribute = -1;
        for (int i = 0; i < 8; ++i) {
            point[i] = -1;
        }
    }
};

} // namespace TiGER
