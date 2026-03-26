#pragma once

#include "cgns_common.h"
#include "cgns_family_boco.h"
#include "cgns_zone.h"
#include "common/definitions.h"

#include <memory>
#include <vector>
#include <string>

namespace TiGER {

class CGNSFile;

class Tiger_INTERNAL CGNSBase {
public:
    CGNSBase();
    CGNSBase(TiGER::CGNSFile *cgnsFile);

    TiGER::CGNSFile *cgnsFile() { return cgnsFile_; }
    TiGER::CGNSZone &getSpecifiedZone(int id);
    CGNS_ENUMT(BCType_t) getFamilyBCType(const std::string &name);

    TiGER::CGNSZone &writeZone(const std::string &zoneName,
                               CGNS_ENUMT(ZoneType_t) type,
                               cgsize_t *size);

    void readBaseInfo();

    void readNFamilies();
    void readFamilyBocos();

    void readNZones();
    void readZones();

    void gotoBase();

    template <typename... Args>
    void gotoNode(Args... args);

private:
    TiGER::CGNSZone &addZone(const std::string &name,
                             CGNS_ENUMT(ZoneType_t) type,
                             cgsize_t *size,
                             int Z);

private:
    TiGER::CGNSFile *cgnsFile_;

    CG_DECLARE_PROPERTY(std::string, name);
    CG_DECLARE_PROPERTY(int, cellDim);
    CG_DECLARE_PROPERTY(int, physDim);
    CG_DECLARE_PROPERTY(int, B);
    CG_DECLARE_PROPERTY(int, nZones);
    CG_DECLARE_PROPERTY(int, nFamilies);

    std::unique_ptr<TiGER::CGNSFamilyBoco> familyBoco_;
    std::vector<std::unique_ptr<TiGER::CGNSZone> > zones_;
};

} // namespace TiGER
