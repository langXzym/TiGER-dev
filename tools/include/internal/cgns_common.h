#pragma once

#include "common/boundary_condition_map.hpp"
#include "logger.hpp"

#include <cgnslib.h>

#include <string>
#include <vector>

constexpr int CG_CHAR_LEN = 66;

#define CG_CHECK_OPERATION(OP)       \
    if ((OP) != CG_OK) {             \
        TiGER_ERROR(cg_get_error()); \
        throw;                       \
    }

#define CG_DECLARE_PROPERTY(TYPE, NAME, ...)                            \
public:                                                                 \
    [[nodiscard]] auto NAME() const -> const TYPE & { return NAME##_; } \
    auto NAME(const TYPE &value) -> decltype(*this) &                   \
    {                                                                   \
        NAME##_ = value;                                                \
        return *this;                                                   \
    }                                                                   \
    auto NAME(TYPE &&value) -> decltype(*this) &                        \
    {                                                                   \
        NAME##_ = std::move(value);                                     \
        return *this;                                                   \
    }                                                                   \
                                                                        \
private:                                                                \
    TYPE NAME##_

namespace TiGER {

static std::string getCGNSFileTypeName(int type)
{
    std::string name;
    if (type == CG_FILE_ADF) {
        name = "CG_FILE_ADF";
    } else if (type == CG_FILE_HDF5) {
        name = "CG_FILE_HDF5";
    } else if (type == CG_FILE_ADF2) {
        name = "CG_FILE_ADF2";
    } else {
        name = "CG_FILE_NONE";
    }
    return name;
}

static std::string convertCGNSElemToMeshType(CGNS_ENUMT(ElementType_t) type)
{
    switch (type) {
        case CGNS_ENUMV(NODE):
            return "vertex";
        case CGNS_ENUMV(BAR_2):
            return "line";
        case CGNS_ENUMV(BAR_3):
            return "line3";
        case CGNS_ENUMV(BAR_4):
            return "line4";
        case CGNS_ENUMV(BAR_5):
            return "line5";
        case CGNS_ENUMV(TRI_3):
            return "triangle";
        case CGNS_ENUMV(TRI_6):
            return "triangle6";
        case CGNS_ENUMV(TRI_9):
            return "triangle9";
        case CGNS_ENUMV(TRI_10):
            return "triangle10";
        case CGNS_ENUMV(TRI_12):
            return "triangle12";
        case CGNS_ENUMV(TRI_15):
            return "triangle15";
        case CGNS_ENUMV(QUAD_4):
            return "quad";
        case CGNS_ENUMV(QUAD_8):
            return "quad8";
        case CGNS_ENUMV(QUAD_9):
            return "quad9";
        case CGNS_ENUMV(QUAD_12):
            return "quad12";
        case CGNS_ENUMV(QUAD_16):
            return "quad16";
        case CGNS_ENUMV(QUAD_25):
            return "quad25";
        case CGNS_ENUMV(TETRA_4):
            return "tetra";
        case CGNS_ENUMV(TETRA_10):
            return "tetra10";
        case CGNS_ENUMV(TETRA_16):
            return "tetra16";
        case CGNS_ENUMV(TETRA_20):
            return "tetra20";
        case CGNS_ENUMV(TETRA_22):
            return "tetra22";
        case CGNS_ENUMV(TETRA_34):
            return "tetra34";
        case CGNS_ENUMV(TETRA_35):
            return "tetra35";
        case CGNS_ENUMV(PYRA_5):
            return "pyramid";
        case CGNS_ENUMV(PYRA_13):
            return "pyramid13";
        case CGNS_ENUMV(PYRA_14):
            return "pyramid14";
        case CGNS_ENUMV(PYRA_21):
            return "pyramid21";
        case CGNS_ENUMV(PYRA_29):
            return "pyramid29";
        case CGNS_ENUMV(PYRA_30):
            return "pyramid30";
        case CGNS_ENUMV(PYRA_50):
            return "pyramid50";
        case CGNS_ENUMV(PYRA_55):
            return "pyramid55";
        case CGNS_ENUMV(PENTA_6):
            return "wedge";
        case CGNS_ENUMV(PENTA_15):
            return "wedge15";
        case CGNS_ENUMV(PENTA_18):
            return "wedge18";
        case CGNS_ENUMV(PENTA_24):
            return "wedge24";
        case CGNS_ENUMV(PENTA_38):
            return "wedge38";
        case CGNS_ENUMV(PENTA_40):
            return "wedge40";
        case CGNS_ENUMV(PENTA_66):
            return "wedge66";
        case CGNS_ENUMV(PENTA_75):
            return "wedge75";
        case CGNS_ENUMV(HEXA_8):
            return "hexahedron";
        case CGNS_ENUMV(HEXA_20):
            return "hexahedron20";
        case CGNS_ENUMV(HEXA_27):
            return "hexahedron27";
        case CGNS_ENUMV(HEXA_32):
            return "hexahedron32";
        case CGNS_ENUMV(HEXA_56):
            return "hexahedron56";
        case CGNS_ENUMV(HEXA_64):
            return "hexahedron64";
        case CGNS_ENUMV(HEXA_98):
            return "hexahedron98";
        case CGNS_ENUMV(HEXA_125):
            return "hexahedron125";
        case CGNS_ENUMV(NGON_n):
            return "polygon";
        case CGNS_ENUMV(NFACE_n):
            return "polyhedron";
        case CGNS_ENUMV(MIXED):
            return "mixed";
        case CGNS_ENUMV(ElementTypeNull):
        case CGNS_ENUMV(ElementTypeUserDefined):
        default:
            return "unknown";
    }
}

static CGNS_ENUMT(ElementType_t) convertMeshTypeToCGNSElem(const std::string &type)
{
    if (type == "vertex") {
        return CGNS_ENUMV(NODE);
    }
    if (type == "line") {
        return CGNS_ENUMV(BAR_2);
    }
    if (type == "line3") {
        return CGNS_ENUMV(BAR_3);
    }
    if (type == "line4") {
        return CGNS_ENUMV(BAR_4);
    }
    if (type == "line5") {
        return CGNS_ENUMV(BAR_5);
    }
    if (type == "triangle") {
        return CGNS_ENUMV(TRI_3);
    }
    if (type == "triangle6") {
        return CGNS_ENUMV(TRI_6);
    }
    if (type == "triangle9") {
        return CGNS_ENUMV(TRI_9);
    }
    if (type == "triangle10") {
        return CGNS_ENUMV(TRI_10);
    }
    if (type == "triangle12") {
        return CGNS_ENUMV(TRI_12);
    }
    if (type == "triangle15") {
        return CGNS_ENUMV(TRI_15);
    }
    if (type == "quad") {
        return CGNS_ENUMV(QUAD_4);
    }
    if (type == "quad8") {
        return CGNS_ENUMV(QUAD_8);
    }
    if (type == "quad9") {
        return CGNS_ENUMV(QUAD_9);
    }
    if (type == "quad12") {
        return CGNS_ENUMV(QUAD_12);
    }
    if (type == "quad16") {
        return CGNS_ENUMV(QUAD_16);
    }
    if (type == "quad25") {
        return CGNS_ENUMV(QUAD_25);
    }
    if (type == "tetra") {
        return CGNS_ENUMV(TETRA_4);
    }
    if (type == "tetra10") {
        return CGNS_ENUMV(TETRA_10);
    }
    if (type == "tetra16") {
        return CGNS_ENUMV(TETRA_16);
    }
    if (type == "tetra20") {
        return CGNS_ENUMV(TETRA_20);
    }
    if (type == "tetra22") {
        return CGNS_ENUMV(TETRA_22);
    }
    if (type == "tetra34") {
        return CGNS_ENUMV(TETRA_34);
    }
    if (type == "tetra35") {
        return CGNS_ENUMV(TETRA_35);
    }
    if (type == "pyramid") {
        return CGNS_ENUMV(PYRA_5);
    }
    if (type == "pyramid13") {
        return CGNS_ENUMV(PYRA_13);
    }
    if (type == "pyramid14") {
        return CGNS_ENUMV(PYRA_14);
    }
    if (type == "pyramid21") {
        return CGNS_ENUMV(PYRA_21);
    }
    if (type == "pyramid29") {
        return CGNS_ENUMV(PYRA_29);
    }
    if (type == "pyramid30") {
        return CGNS_ENUMV(PYRA_30);
    }
    if (type == "pyramid50") {
        return CGNS_ENUMV(PYRA_50);
    }
    if (type == "pyramid55") {
        return CGNS_ENUMV(PYRA_55);
    }
    if (type == "wedge") {
        return CGNS_ENUMV(PENTA_6);
    }
    if (type == "wedge15") {
        return CGNS_ENUMV(PENTA_15);
    }
    if (type == "wedge18") {
        return CGNS_ENUMV(PENTA_18);
    }
    if (type == "wedge24") {
        return CGNS_ENUMV(PENTA_24);
    }
    if (type == "wedge38") {
        return CGNS_ENUMV(PENTA_38);
    }
    if (type == "wedge40") {
        return CGNS_ENUMV(PENTA_40);
    }
    if (type == "wedge66") {
        return CGNS_ENUMV(PENTA_66);
    }
    if (type == "wedge75") {
        return CGNS_ENUMV(PENTA_75);
    }
    if (type == "hexahedron") {
        return CGNS_ENUMV(HEXA_8);
    }
    if (type == "hexahedron20") {
        return CGNS_ENUMV(HEXA_20);
    }
    if (type == "hexahedron27") {
        return CGNS_ENUMV(HEXA_27);
    }
    if (type == "hexahedron32") {
        return CGNS_ENUMV(HEXA_32);
    }
    if (type == "hexahedron56") {
        return CGNS_ENUMV(HEXA_56);
    }
    if (type == "hexahedron64") {
        return CGNS_ENUMV(HEXA_64);
    }
    if (type == "hexahedron98") {
        return CGNS_ENUMV(HEXA_98);
    }
    if (type == "hexahedron125") {
        return CGNS_ENUMV(HEXA_125);
    }
    if (type == "polygon") {
        return CGNS_ENUMV(NGON_n);
    }
    if (type == "polyhedron") {
        return CGNS_ENUMV(NFACE_n);
    }
    if (type == "mixed") {
        return CGNS_ENUMV(MIXED);
    }

    return CGNS_ENUMV(ElementTypeNull);
}

static CGNS_ENUMT(BCType_t) convertCGNSBCType(TiGER::BoundaryCondition type)
{
    switch (type) {
        case TiGER::BoundaryCondition::UserDefined:
            return CGNS_ENUMV(BCTypeUserDefined);
        case TiGER::BoundaryCondition::AxisymmetricWedge:
            return CGNS_ENUMV(BCAxisymmetricWedge);
        case TiGER::BoundaryCondition::DegenerateLine:
            return CGNS_ENUMV(BCDegenerateLine);
        case TiGER::BoundaryCondition::DegeneratePoint:
            return CGNS_ENUMV(BCDegeneratePoint);
        case TiGER::BoundaryCondition::Dirichlet:
            return CGNS_ENUMV(BCDirichlet);
        case TiGER::BoundaryCondition::Extrapolate:
            return CGNS_ENUMV(BCExtrapolate);
        case TiGER::BoundaryCondition::Farfield:
            return CGNS_ENUMV(BCFarfield);
        case TiGER::BoundaryCondition::General:
            return CGNS_ENUMV(BCGeneral);
        case TiGER::BoundaryCondition::Inflow:
            return CGNS_ENUMV(BCInflow);
        case TiGER::BoundaryCondition::InflowSubsonic:
            return CGNS_ENUMV(BCInflowSubsonic);
        case TiGER::BoundaryCondition::InflowSupersonic:
            return CGNS_ENUMV(BCInflowSupersonic);
        case TiGER::BoundaryCondition::Neumann:
            return CGNS_ENUMV(BCNeumann);
        case TiGER::BoundaryCondition::Outflow:
            return CGNS_ENUMV(BCOutflow);
        case TiGER::BoundaryCondition::OutflowSubsonic:
            return CGNS_ENUMV(BCOutflowSubsonic);
        case TiGER::BoundaryCondition::OutflowSupersonic:
            return CGNS_ENUMV(BCOutflowSupersonic);
        case TiGER::BoundaryCondition::SymmetryPlane:
            return CGNS_ENUMV(BCSymmetryPlane);
        case TiGER::BoundaryCondition::SymmetryPolar:
            return CGNS_ENUMV(BCSymmetryPolar);
        case TiGER::BoundaryCondition::TunnelInflow:
            return CGNS_ENUMV(BCTunnelInflow);
        case TiGER::BoundaryCondition::TunnelOutflow:
            return CGNS_ENUMV(BCTunnelOutflow);
        case TiGER::BoundaryCondition::Wall:
            return CGNS_ENUMV(BCWall);
        case TiGER::BoundaryCondition::WallInviscid:
            return CGNS_ENUMV(BCWallInviscid);
        case TiGER::BoundaryCondition::WallViscous:
            return CGNS_ENUMV(BCWallViscous);
        case TiGER::BoundaryCondition::WallViscousHeatFlux:
            return CGNS_ENUMV(BCWallViscousHeatFlux);
        case TiGER::BoundaryCondition::WallViscousIsothermal:
            return CGNS_ENUMV(BCWallViscousIsothermal);
        case TiGER::BoundaryCondition::FamilySpecified:
        case TiGER::BoundaryCondition::Symmetry:
            return CGNS_ENUMV(BCSymmetryPlane);
        case TiGER::BoundaryCondition::AdjacentGrid:
        case TiGER::BoundaryCondition::MatchNoPush:
        case TiGER::BoundaryCondition::Inlet:
        case TiGER::BoundaryCondition::Outlet:
        case TiGER::BoundaryCondition::PeriodicSymmetry:
        case TiGER::BoundaryCondition::Null:
            return CGNS_ENUMV(BCTypeNull);
    }
}

static CGNS_ENUMT(GridLocation_t) convertCGNSGridLoction(TiGER::GridLocation type)
{
    switch (type) {
        case TiGER::GridLocation::PointInt:
            return CGNS_ENUMV(Vertex);
        case TiGER::GridLocation::CellInt:
            return CGNS_ENUMV(FaceCenter);
        default:
            return CGNS_ENUMV(FaceCenter);
    }
}

static TiGER::GridLocation convertCGNSGridLoction(CGNS_ENUMT(GridLocation_t) type)
{
    switch (type) {
        case CGNS_ENUMV(Vertex):
            return TiGER::GridLocation::PointInt;
        case CGNS_ENUMV(FaceCenter):
            return TiGER::GridLocation::CellInt;
        default:
            return TiGER::GridLocation::Default;
    }
}

static TiGER::BoundaryCondition convertTiGERBCType(CGNS_ENUMT(BCType_t) type)
{
    switch (type) {
        case CGNS_ENUMV(BCTypeUserDefined):
            return TiGER::BoundaryCondition::UserDefined;
        case CGNS_ENUMV(BCAxisymmetricWedge):
            return TiGER::BoundaryCondition::AxisymmetricWedge;
        case CGNS_ENUMV(BCDegenerateLine):
            return TiGER::BoundaryCondition::DegenerateLine;
        case CGNS_ENUMV(BCDegeneratePoint):
            return TiGER::BoundaryCondition::DegeneratePoint;
        case CGNS_ENUMV(BCDirichlet):
            return TiGER::BoundaryCondition::Dirichlet;
        case CGNS_ENUMV(BCExtrapolate):
            return TiGER::BoundaryCondition::Extrapolate;
        case CGNS_ENUMV(BCFarfield):
            return TiGER::BoundaryCondition::Farfield;
        case CGNS_ENUMV(BCGeneral):
            return TiGER::BoundaryCondition::General;
        case CGNS_ENUMV(BCInflow):
            return TiGER::BoundaryCondition::Inflow;
        case CGNS_ENUMV(BCInflowSubsonic):
            return TiGER::BoundaryCondition::InflowSubsonic;
        case CGNS_ENUMV(BCInflowSupersonic):
            return TiGER::BoundaryCondition::InflowSupersonic;
        case CGNS_ENUMV(BCNeumann):
            return TiGER::BoundaryCondition::Neumann;
        case CGNS_ENUMV(BCOutflow):
            return TiGER::BoundaryCondition::Outflow;
        case CGNS_ENUMV(BCOutflowSubsonic):
            return TiGER::BoundaryCondition::OutflowSubsonic;
        case CGNS_ENUMV(BCOutflowSupersonic):
            return TiGER::BoundaryCondition::OutflowSupersonic;
        case CGNS_ENUMV(BCSymmetryPlane):
            return TiGER::BoundaryCondition::Symmetry;
        case CGNS_ENUMV(BCSymmetryPolar):
            return TiGER::BoundaryCondition::Symmetry;
        case CGNS_ENUMV(BCTunnelInflow):
            return TiGER::BoundaryCondition::TunnelInflow;
        case CGNS_ENUMV(BCTunnelOutflow):
            return TiGER::BoundaryCondition::TunnelOutflow;
        case CGNS_ENUMV(BCWall):
            return TiGER::BoundaryCondition::Wall;
        case CGNS_ENUMV(BCWallInviscid):
            return TiGER::BoundaryCondition::WallInviscid;
        case CGNS_ENUMV(BCWallViscous):
            return TiGER::BoundaryCondition::WallViscous;
        case CGNS_ENUMV(BCWallViscousHeatFlux):
            return TiGER::BoundaryCondition::WallViscousHeatFlux;
        case CGNS_ENUMV(BCWallViscousIsothermal):
            return TiGER::BoundaryCondition::WallViscousIsothermal;
        case CGNS_ENUMV(BCTypeNull):
        default:
            return TiGER::BoundaryCondition::Null;
    }
}

static std::vector<int> meshToCGNSOrder(std::string type)
{
    if (type == "wedge") {
        // return std::vector<int>{0, 1, 2, 3, 4, 5};
        return std::vector<int>{0, 2, 1, 3, 5, 4};
    }
    return std::vector<int>();
}

static std::vector<int> meshToCGNSOrder(CGNS_ENUMT(ElementType_t) type)
{
    if (type == CGNS_ENUMV(PENTA_6)) {
        // return std::vector<int>{0, 1, 2, 3, 4, 5};
        return std::vector<int>{0, 2, 1, 3, 5, 4};
    }
    return std::vector<int>();
}
} // namespace TiGER
