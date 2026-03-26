#pragma once
#ifndef _TMESHSURF_GAP_STITCHING_H_
#define _TMESHSURF_GAP_STITCHING_H_
#include "../common/parameters.h"
#include <sstream>

namespace TiGER {
class GapStitchingParameter : public APIPara {
public:
    DEFINE_SETTER(double, stitching_eps, GapStitchingParameter, 1e-3);
};
} // namespace TiGER

#endif // _TMESHSURF_REPAIR_H_
