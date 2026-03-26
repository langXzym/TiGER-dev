#pragma once
#ifndef DISCRETIZE_CURVE_PARAMETERS_H_
#define DISCRETIZE_CURVE_PARAMETERS_H_
#include "common/parameters.h"
namespace TiGER {
struct CurveParameters : public APIPara {
public:
    enum SplineVariable {
        Arclength = 0,
        x,
        y,
        z
    };
    DEFINE_SETTER(bool, grid1d_reverse, CurveParameters, false);
    DEFINE_SETTER(SplineVariable,
                  grid1d_splinevariable,
                  CurveParameters,
                  SplineVariable::Arclength);
    DEFINE_SETTER(int, grid1d_smooth_time, CurveParameters, 3);
};

struct CurveParametersDimension : public APIPara {
public:
    DEFINE_SETTER(double, grid1d_deviation, CurveParametersDimension, 0);
    DEFINE_SETTER(double, grid1d_angle, CurveParametersDimension, 0);
    DEFINE_SETTER(double, grid1d_delta_s, CurveParametersDimension, 0);
    DEFINE_SETTER(int, grid1d_dimension, CurveParametersDimension, 0);
    DEFINE_SETTER(int, grid1d_max_dimension, CurveParametersDimension, 1024);
    DEFINE_SETTER(bool, grid1d_use_database_curvature, CurveParametersDimension, false);
};

class CurveParametersShape : public CurveParameters {
public:
    DEFINE_SETTER2(double,
                   grid1d_max_angle,
                   0,
                   double,
                   grid1d_max_deviation,
                   0,
                   ShapePara,
                   CurveParametersShape);
};

class CurveParametersGeometric : public CurveParameters {
public:
    DEFINE_SETTER(double, grid1d_begin_s, CurveParametersGeometric, 0);
    DEFINE_SETTER(double, grid1d_end_s, CurveParametersGeometric, 0);
    DEFINE_SETTER(int, grid1d_dimension, CurveParametersGeometric, 0);
    DEFINE_SETTER(int, grid1d_max_dimension, CurveParametersGeometric, 1024);
};
class CurveParametersTanh : public CurveParameters {
public:
    DEFINE_SETTER(double, grid1d_begin_s, CurveParametersTanh, 0);
    DEFINE_SETTER(double, grid1d_end_s, CurveParametersTanh, 0);
    DEFINE_SETTER(int, grid1d_dimension, CurveParametersTanh, 0);
};
class CurveParametersAutomatic : public CurveParameters {};
class CurveParametersGrowth : public CurveParameters {
public:
    struct GrowthPara { 
        GrowthPara()
            : space(0.0),
            grid1d_total_height(0.0),
            grid1d_growth_rate(0.0),
            grid1d_number_of_layer(0)
        {}

        double space;

        // 这三个参数不能同时设置，只能设置其中两个，第三个必须设置为负数
        double grid1d_total_height;
        double grid1d_growth_rate;
        int grid1d_number_of_layer;
    };

    DEFINE_SETTER(GrowthPara, grid1d_begin, CurveParametersGrowth, GrowthPara());
    DEFINE_SETTER(GrowthPara, grid1d_end, CurveParametersGrowth, GrowthPara());
    DEFINE_SETTER(double, grid1d_middle_spacing, CurveParametersGrowth, std::numeric_limits<double>::max());
    DEFINE_SETTER(int, grid1d_dimension, CurveParametersGrowth, 0);
    DEFINE_SETTER(bool, grid1d_optimize_dimension, CurveParametersGrowth, false);

};

} // namespace TiGER

#endif // _DISCRETIZE_CURVE_PARAMETERS_H_
