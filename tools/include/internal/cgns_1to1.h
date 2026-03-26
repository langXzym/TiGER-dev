#pragma once

#include "cgns_common.h"

namespace TiGER {
class CGNSZone;

class CGNS1To1 {
public:
    CGNS1To1();
    CGNS1To1(TiGER::CGNSZone *zone);

private:
    TiGER::CGNSZone *zone_;
};
} // namespace TiGER
