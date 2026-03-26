#pragma once

#include "common/definitions.h"

#include "cgns_common.h"

namespace TiGER {
class Tiger_INTERNAL CGNSDataClass {
public:
    static void write(CGNS_ENUMT(DataClass_t) type);
    void read();

private:
    CG_DECLARE_PROPERTY(CGNS_ENUMT(DataClass_t), type);
};
} // namespace TiGER
