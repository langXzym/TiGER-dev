#pragma once

#include "cgns_common.h"

namespace TiGER {
class CGNSBase;

class CGNSFamilyBoco {
public:
    CGNSFamilyBoco();
    CGNSFamilyBoco(TiGER::CGNSBase *base);

    CGNS_ENUMT(BCType_t) getType(const std::string &regionName);

    void readFamily(int F);

private:
    TiGER::CGNSBase *base_;

    std::map<std::string, CGNS_ENUMT(BCType_t)> bcMap_;
};

} // namespace TiGER
