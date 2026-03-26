#pragma once

#include "cgns_common.h"
#include "common/definitions.h"

#include <Eigen/Dense>

namespace TiGER {

class CGNSZone;

class Tiger_INTERNAL CGNSBoco {
public:
    using arrayi3 = std::array<int, 3>; 

    CGNSBoco();
    CGNSBoco(TiGER::CGNSZone *zone);

    void writeGridlocation(CGNS_ENUMT(GridLocation_t) location);

    void readGridlocation();

    void readBocoInfo();
    void readBoco();

private:
    TiGER::CGNSZone *zone_;

    CG_DECLARE_PROPERTY(std::string, name);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(BCType_t), type);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(PointSetType_t), ptsetType);
    CG_DECLARE_PROPERTY(cgsize_t, npnts);
    CG_DECLARE_PROPERTY(std::vector<cgsize_t>, pnts);
    CG_DECLARE_PROPERTY(int, BC);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(GridLocation_t), location);

    CG_DECLARE_PROPERTY(arrayi3, normalIndex);
    CG_DECLARE_PROPERTY(cgsize_t, normalListSize);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(DataType_t), normalDataType);
    CG_DECLARE_PROPERTY(Eigen::VectorXd, normalList);
    CG_DECLARE_PROPERTY(int, ndataset);
};
} // namespace TiGER
