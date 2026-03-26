#pragma once
#ifndef _DISCRETIZE_REMESH_PARAMETERS_H_
#define _DISCRETIZE_REMESH_PARAMETERS_H_
#include "common/parameters.h"
#include <iostream>
#include <sstream>

namespace TiGER {
class RemeshParameters : public APIPara {
public:
    std::string toCommandLineString() const
    {
        std::cout << "2025.3.17\n";
        std::stringstream ss;
        ss << "--iteration " << remesh_iteration_number << " ";
        ss << "-e " << remesh_eps_rel << " ";
        ss << "-l " << remesh_init_len << " ";
        ss << "--const-size " << remesh_const_size << " ";
        ss << "--hmax " << remesh_rhmax << " ";
        ss << "--hmin " << remesh_rhmin << " ";
        ss << "--beta " << remesh_rbeta << " ";
        if (remesh_b_sizefunction) {
            ss << "--size_function"
               << " ";
        }

        ss << "--is-outside " << remesh_is_outside << " ";

        if (remesh_b_no_inter_check) {
            ss << "--no-inter"
               << " ";
        }
        if (remesh_b_nofeature) {
            ss << "--no-feature"
               << " ";
        }
        ss << "--flen " << remesh_feature_len << " ";
        ss << "--fangle " << remesh_feature_angle << " ";
        ss << "--split " << remesh_split_num << " ";
        ss << "--collapse " << remesh_collapse_num << " ";
        ss << "--swap " << remesh_swap_num << " ";
        // ss << "--log-level " << remesh_log_level << " ";
        ss << "--smooth " << remesh_smooth_num;

        return ss.str();
    };

    // Define setters and getters for each variable
    DEFINE_SETTER(int, remesh_iteration_number, RemeshParameters, 5);
    DEFINE_SETTER(double, remesh_const_size, RemeshParameters, 0);
    DEFINE_SETTER(double, remesh_eps_rel, RemeshParameters, 1e-3);
    DEFINE_SETTER(bool, remesh_is_no_intersection, RemeshParameters, false);
    DEFINE_SETTER(bool, remesh_quality_angle, RemeshParameters, false);
    DEFINE_SETTER(bool, remesh_debug_output, RemeshParameters, false);
    DEFINE_SETTER(bool, remesh_use_adaptive_size, RemeshParameters, false);
    DEFINE_SETTER(double, remesh_init_len, RemeshParameters, 0.01);
    DEFINE_SETTER(double, remesh_rhmax, RemeshParameters, 0);
    DEFINE_SETTER(double, remesh_rhmin, RemeshParameters, 0);
    DEFINE_SETTER(double, remesh_rbeta, RemeshParameters, 1.2);
    DEFINE_SETTER(double, remesh_feature_len, RemeshParameters, 0.01);
    DEFINE_SETTER(double, remesh_feature_angle, RemeshParameters, 45);
    DEFINE_SETTER(double, remesh_curve_angle, RemeshParameters, 120.0);
    DEFINE_SETTER(bool, remesh_b_nofeature, RemeshParameters, false);
    DEFINE_SETTER(bool, remesh_b_no_inter_check, RemeshParameters, false);
    DEFINE_SETTER(bool, remesh_b_sizefunction, RemeshParameters, false);
    DEFINE_SETTER(bool, remesh_b_adaptive, RemeshParameters, false);
    DEFINE_SETTER(int, remesh_split_num, RemeshParameters, 1);
    DEFINE_SETTER(int, remesh_collapse_num, RemeshParameters, 1);
    DEFINE_SETTER(int, remesh_swap_num, RemeshParameters, 1);
    DEFINE_SETTER(int, remesh_smooth_num, RemeshParameters, 1);
    DEFINE_SETTER(double, remesh_is_outside, RemeshParameters, -1);
    DEFINE_SETTER(int, remesh_log_level, RemeshParameters, -1);
};
} // namespace TiGER

#endif // _DISCRETIZE_CURVE_PARAMETERS_H_
