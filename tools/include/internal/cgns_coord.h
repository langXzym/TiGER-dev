#pragma once

#include "cgns_common.h"
#include "common/definitions.h"

#include <Eigen/Dense>

namespace TiGER {

class CGNSZone;

class Tiger_INTERNAL CGNSCoord {
public:
    CGNSCoord();
    CGNSCoord(TiGER::CGNSZone *zone);

    void readCoordInfo();
    void readCoord();

private:
    TiGER::CGNSZone *zone_;

    CG_DECLARE_PROPERTY(Eigen::VectorXd, coord);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(DataType_t), type);
    CG_DECLARE_PROPERTY(std::string, name);
    CG_DECLARE_PROPERTY(cgsize_t, rmin);
    CG_DECLARE_PROPERTY(cgsize_t, rmax);
    CG_DECLARE_PROPERTY(int, C);
};

} // namespace TiGER
