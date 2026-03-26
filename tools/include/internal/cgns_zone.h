#pragma once

#include "common/definitions.h"

#include "cgns_boco.h"
#include "cgns_common.h"
#include "cgns_coord.h"
#include "cgns_section.h"

#include <Eigen/Dense>
#include <memory>
#include <vector>
#include <string>
#include <array>

namespace TiGER {

class CGNSBase;

class Tiger_INTERNAL CGNSZone {
public:
    using arraycg3 = std::array<cgsize_t, 3>;

    CGNSZone();
    CGNSZone(TiGER::CGNSBase *base);

    // 基础对象访问
    TiGER::CGNSBase *base() { return base_; }

    // 对象管理接口
    TiGER::CGNSCoord &getSpecifiedCoord(int id);
    TiGER::CGNSBoco &getSpecifiedBoco(int id);
    TiGER::CGNSSection &getSpecifiedSection(int id);

    // 写入接口
    TiGER::CGNSCoord &writeCoord(const Eigen::VectorXd &coord,
                                 CGNS_ENUMT(DataType_t) type,
                                 const std::string &name);

    TiGER::CGNSSection &writeSection(const std::string &name,
                                     CGNS_ENUMT(ElementType_t) type,
                                     cgsize_t start,
                                     cgsize_t end,
                                     int nbndry,
                                     const std::vector<cgsize_t> &elements);

    TiGER::CGNSSection &writePolySection(const std::string &name,
                                         CGNS_ENUMT(ElementType_t) type,
                                         cgsize_t start,
                                         cgsize_t end,
                                         int nbndry,
                                         const std::vector<cgsize_t> &elements,
                                         const std::vector<cgsize_t> &offset);

    TiGER::CGNSSection &writePolyElementsPartial(const std::string &name,
                                                 CGNS_ENUMT(ElementType_t) type,
                                                 cgsize_t start,
                                                 cgsize_t end,
                                                 int nbndry,
                                                 const std::vector<cgsize_t> &elements,
                                                 const std::vector<cgsize_t> &offset);

    TiGER::CGNSSection &writePolyElementsGeneral(const std::string &name,
                                                 CGNS_ENUMT(ElementType_t) type,
                                                 cgsize_t start,
                                                 cgsize_t end,
                                                 int nbndry,
                                                 const std::vector<cgsize_t> &elements,
                                                 const std::vector<cgsize_t> &offset);

    TiGER::CGNSBoco &writeBoco(const std::string &name,
                               CGNS_ENUMT(BCType_t) type,
                               CGNS_ENUMT(PointSetType_t) ptsetType,
                               const std::vector<cgsize_t> &pnts);

    // 读取接口
    void readZoneInfo();
    void readZone();
    void readType();

    void readNCoords();
    void readCoord();

    void readNBocos();
    void readBocos();

    void readNSections();
    void readSections();

    void gotoZone();

    template <typename... Args>
    void gotoNode(Args... args);

private:
    // 内部工厂方法
    TiGER::CGNSCoord &addCoord(const Eigen::VectorXd &coords,
                               CGNS_ENUMT(DataType_t) type,
                               const std::string &name,
                               int C);

    TiGER::CGNSSection &addSection(const std::string &name,
                                   CGNS_ENUMT(ElementType_t) type,
                                   cgsize_t start,
                                   cgsize_t end,
                                   int nbndry,
                                   const std::vector<cgsize_t> &elements,
                                   const std::vector<cgsize_t> &offset,
                                   int S);

    TiGER::CGNSBoco &addBoco(const std::string &name,
                             CGNS_ENUMV(BCType_t) type,
                             CGNS_ENUMV(PointSetType_t) ptsetType,
                             cgsize_t npnts,
                             const std::vector<cgsize_t> &pnts,
                             int BC);

private:
    TiGER::CGNSBase *base_;

    CG_DECLARE_PROPERTY(std::string, name);
    CG_DECLARE_PROPERTY(arraycg3, size);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(ZoneType_t), type);
    CG_DECLARE_PROPERTY(int, Z);
    CG_DECLARE_PROPERTY(int, nCoords);
    CG_DECLARE_PROPERTY(int, nBocos);
    CG_DECLARE_PROPERTY(int, nSections);

    std::vector<std::unique_ptr<TiGER::CGNSCoord> > coords_;
    std::vector<std::unique_ptr<TiGER::CGNSSection> > sections_;
    std::vector<std::unique_ptr<TiGER::CGNSBoco> > bocos_;
};

} // namespace TiGER
