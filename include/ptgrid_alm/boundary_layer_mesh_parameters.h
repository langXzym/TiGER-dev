
#pragma once
#ifndef _BOUNDARY_LAYER_PARAMETERS_H_
#define _BOUNDARY_LAYER_PARAMETERS_H_
#include "../common/parameters.h"
#include "tetgrid_dt/tetrahedral_mesh_parameters.h"
namespace TiGER {
struct ALMBoundaryLayerParameters : public APIPara {
    DEFINE_SETTER(bool, vgrid_multiple_normal, ALMBoundaryLayerParameters, false);
    DEFINE_SETTER(int, vgrid_number_of_layer, ALMBoundaryLayerParameters, 10);
    DEFINE_SETTER(double, vgrid_step_length, ALMBoundaryLayerParameters, 1);
    DEFINE_SETTER(std::vector<int>, vgrid_number_of_layer_vec, ALMBoundaryLayerParameters, {});
    DEFINE_SETTER(std::vector<double>, vgrid_step_length_vec, ALMBoundaryLayerParameters, {});
    DEFINE_SETTER(int, vgrid_max_layer_diff, ALMBoundaryLayerParameters, 6);
    DEFINE_SETTER(double, vgrid_ratio, ALMBoundaryLayerParameters, 1.2);
    DEFINE_SETTER(std::vector<double>,vgrid_max_skewness,ALMBoundaryLayerParameters,(std::vector<double>{0.9, 1}));
    DEFINE_SETTER(std::vector<double>,vgrid_max_orth,ALMBoundaryLayerParameters,(std::vector<double>{1, 1})); 
    DEFINE_SETTER(double, vgrid_isotropic_height, ALMBoundaryLayerParameters, 1.0);
    DEFINE_SETTER(double, vgrid_clearance, ALMBoundaryLayerParameters, 0.7);
    DEFINE_SETTER(bool, vgrid_output_io, ALMBoundaryLayerParameters, true);

};
struct FullBoundaryLayerParameters : public APIPara {
    DEFINE_SETTER(bool, multiple_normal, FullBoundaryLayerParameters, true);
    DEFINE_SETTER(bool, multiple_fast_intersection, FullBoundaryLayerParameters, true);
    DEFINE_SETTER(bool, multiple_preMultiple, FullBoundaryLayerParameters, false);
    DEFINE_SETTER(int, multiple_number_of_layer, FullBoundaryLayerParameters, 10);
    DEFINE_SETTER(double, multiple_step_length, FullBoundaryLayerParameters, 1.0);
    DEFINE_SETTER(std::vector<int>, multiple_number_of_layer_vec, FullBoundaryLayerParameters, {});
    DEFINE_SETTER(std::vector<double>, multiple_step_length_vec, FullBoundaryLayerParameters, {});
    DEFINE_SETTER(int, multiple_max_layer_diff, FullBoundaryLayerParameters, 6);
    DEFINE_SETTER(double, multiple_ratio, FullBoundaryLayerParameters, 1.2);
    DEFINE_SETTER(double, multiple_aniso_iso_blend, FullBoundaryLayerParameters, 1.0);
    DEFINE_SETTER(double, multiple_max_skewness, FullBoundaryLayerParameters, 0.9);
    DEFINE_SETTER(double, multiple_isotropic_height, FullBoundaryLayerParameters, 1.0);
    DEFINE_SETTER(double, multiple_delay_skew_criteria, FullBoundaryLayerParameters, 1.0);
    DEFINE_SETTER(double, multiple_max_angle, FullBoundaryLayerParameters, 180);
    DEFINE_SETTER(double, multiple_equi_volume, FullBoundaryLayerParameters, 1);
    DEFINE_SETTER(double, multiple_equi_angle, FullBoundaryLayerParameters, 1);
    DEFINE_SETTER(double, multiple_centroid, FullBoundaryLayerParameters, 1);
    DEFINE_SETTER(int, multiple_isotropic_layer, FullBoundaryLayerParameters, 0);
    DEFINE_SETTER(int, multiple_collision_buffer, FullBoundaryLayerParameters, 1.0);
    DEFINE_SETTER(int, multiple_smooth_times, FullBoundaryLayerParameters, 20);
    DEFINE_SETTER(bool, multiple_output_io, FullBoundaryLayerParameters, true);

};
struct HybridParameters
    : virtual public ALMBoundaryLayerParameters,
      virtual public FullBoundaryLayerParameters
    , virtual public TetrahedraParameters
{};
} // namespace TiGER

#endif // _DISCRETIZE_CURVE_PARAMETERS_H_
