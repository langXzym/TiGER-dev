#pragma once
#ifndef _DT_tri_PARAMETERS_H_
#define _DT_tri_PARAMETERS_H_
#include "../common/parameters.h"
namespace TiGER {
class TriangleDealunay : public APIPara {
    DEFINE_SETTER(bool, debug, TriangleDealunay, true);           // 是否细化
    DEFINE_SETTER(bool, refine, TriangleDealunay, true);          // 是否细化
    DEFINE_SETTER(bool, Imprint, TriangleDealunay, true);         // 是否压印
    DEFINE_SETTER(int, infolevel, TriangleDealunay, 1);           // 是否细化
    DEFINE_SETTER(double, sizealpha, TriangleDealunay, 0.7);      // 网格过渡尺寸，默认1，越小越密
    DEFINE_SETTER(std::vector<int>, layer, TriangleDealunay, {}); // dig by layer
    DEFINE_SETTER(std::vector<double>,
                  hole,
                  TriangleDealunay,
                  {}); // dig hole by coords input:x,y,x,y,x,y
    DEFINE_SETTER(std::vector<int>,
                  keep,
                  TriangleDealunay,
                  {}); // 原始的三角形的form，用于特别的保留输入
};

} // namespace TiGER

#endif // _EXTRUDE_PARAMETERS_H_
