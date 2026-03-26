#pragma once

#include "cgns_common.h"
#include "common/definitions.h"

namespace TiGER {

class CGNSZone;
class Mesh;

class Tiger_INTERNAL CGNSSection {
public:
    CGNSSection();
    CGNSSection(TiGER::CGNSZone* zone);

    void readSection();
    void readElements();
    void readPartialElementsSize(cgsize_t start, cgsize_t end);
    void readPartialElements(cgsize_t start, cgsize_t end);

    static int npe(CGNS_ENUMT(ElementType_t) type);

private:
    TiGER::CGNSZone* zone_;

    CG_DECLARE_PROPERTY(std::string, name);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(ElementType_t), type);
    CG_DECLARE_PROPERTY(cgsize_t, start);
    CG_DECLARE_PROPERTY(cgsize_t, end);
    CG_DECLARE_PROPERTY(int, nbndry);
    CG_DECLARE_PROPERTY(int, S);
    CG_DECLARE_PROPERTY(std::vector<cgsize_t>, elements);
    CG_DECLARE_PROPERTY(std::vector<cgsize_t>, offset);
    
    CG_DECLARE_PROPERTY(cgsize_t, nElements);
    CG_DECLARE_PROPERTY(cgsize_t, elemDataSize);
    CG_DECLARE_PROPERTY(int, parentFlag);
    CG_DECLARE_PROPERTY(cgsize_t, parentData);
};
} // namespace TiGER
