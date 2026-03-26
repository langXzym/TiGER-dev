#pragma once
#ifndef _TMESHSURF_IMPRINT_H_
#define _TMESHSURF_IMPRINT_H_
#include "../common/parameters.h"
#include <sstream>

namespace TiGER {
class ImprintParameter : public APIPara {
public:
    DEFINE_SETTER(double, imprint_eps, ImprintParameter, 1e-3);
    DEFINE_SETTER(double, imprint_collpase_eps, ImprintParameter, 1e-8);
};
} // namespace TiGER

#endif // _TMESHSURF_REPAIR_H_
