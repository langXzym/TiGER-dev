#pragma once

#include "common/exception.hpp"

#include <Eigen/Dense>
#include <unordered_map>

#define VTK_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

static std::string getVTKCellTypeName(int cellType)
{
    switch (cellType) {
        case 0:
            return "empty";
        case 1:
            return "vertex";
        case 2:
            return "poly_vertex";
        case 3:
            return "line";
        case 4:
            return "poly_line";
        case 5:
            return "triangle";
        case 6:
            return "triangle_strip";
        case 7:
            return "polygon";
        case 8:
            return "pixel";
        case 9:
            return "quad";
        case 10:
            return "tetra";
        case 11:
            return "voxel";
        case 12:
            return "hexahedron";
        case 13:
            return "wedge";
        case 14:
            return "pyramid";
        case 15:
            return "penta_prism";
        case 16:
            return "hexa_prism";
        case 21:
            return "line3";
        case 22:
            return "triangle6";
        case 23:
            return "quad8";
        case 24:
            return "tetra10";
        case 25:
            return "hexahedron20";
        case 26:
            return "wedge15";
        case 27:
            return "pyramid13";
        case 28:
            return "quad9";
        case 29:
            return "hexahedron27";
        case 30:
            return "quad6";
        case 31:
            return "wedge12";
        case 32:
            return "wedge18";
        case 33:
            return "hexahedron24";
        case 34:
            return "triangle7";
        case 35:
            return "line4";
        case 42:
            return "polyhedron";
        // Higher order elements
        case 68:
            return "VTK_LAGRANGE_CURVE";
        case 69:
            return "VTK_LAGRANGE_TRIANGLE";
        case 70:
            return "VTK_LAGRANGE_QUADRILATERAL";
        case 71:
            return "VTK_LAGRANGE_TETRAHEDRON";
        case 72:
            return "VTK_LAGRANGE_HEXAHEDRON";
        case 73:
            return "VTK_LAGRANGE_WEDGE";
        case 74:
            return "VTK_LAGRANGE_PYRAMID";
        // Bezier elements
        case 75:
            return "VTK_BEZIER_CURVE";
        case 76:
            return "VTK_BEZIER_TRIANGLE";
        case 77:
            return "VTK_BEZIER_QUADRILATERAL";
        case 78:
            return "VTK_BEZIER_TETRAHEDRON";
        case 79:
            return "VTK_BEZIER_HEXAHEDRON";
        case 80:
            return "VTK_BEZIER_WEDGE";
        case 81:
            return "VTK_BEZIER_PYRAMID";
        default:
            return "UnknownCellType(" + std::to_string(cellType) + ")";
    }
}

static int getMeshIOToVtkType(const std::string &cellType)
{
    if (cellType == "empty") {
        return 0;
    }
    if (cellType == "vertex") {
        return 1;
    }
    if (cellType == "poly_vertex") {
        return 2;
    }
    if (cellType == "line") {
        return 3;
    }
    if (cellType == "poly_line") {
        return 4;
    }
    if (cellType == "triangle") {
        return 5;
    }
    if (cellType == "triangle_strip") {
        return 6;
    }
    if (cellType == "polygon") {
        return 7;
    }
    if (cellType == "pixel") {
        return 8;
    }
    if (cellType == "quad") {
        return 9;
    }
    if (cellType == "tetra") {
        return 10;
    }
    if (cellType == "voxel") {
        return 11;
    }
    if (cellType == "hexahedron") {
        return 12;
    }
    if (cellType == "wedge") {
        return 13;
    }
    if (cellType == "pyramid") {
        return 14;
    }
    if (cellType == "penta_prism") {
        return 15;
    }
    if (cellType == "hexa_prism") {
        return 16;
    }
    if (cellType == "line3") {
        return 21;
    }
    if (cellType == "triangle6") {
        return 22;
    }
    if (cellType == "quad8") {
        return 23;
    }
    if (cellType == "tetra10") {
        return 24;
    }
    if (cellType == "hexahedron20") {
        return 25;
    }
    if (cellType == "wedge15") {
        return 26;
    }
    if (cellType == "pyramid13") {
        return 27;
    }
    if (cellType == "quad9") {
        return 28;
    }
    if (cellType == "hexahedron27") {
        return 29;
    }
    if (cellType == "quad6") {
        return 30;
    }
    if (cellType == "wedge12") {
        return 31;
    }
    if (cellType == "wedge18") {
        return 32;
    }
    if (cellType == "hexahedron24") {
        return 33;
    }
    if (cellType == "triangle7") {
        return 34;
    }
    if (cellType == "line4") {
        return 35;
    }
    if (cellType == "polyhedron") {
        return 42;
    }
    // Higher order elements
    if (cellType == "VTK_LAGRANGE_CURVE") {
        return 68;
    }
    if (cellType == "VTK_LAGRANGE_TRIANGLE") {
        return 69;
    }
    if (cellType == "VTK_LAGRANGE_QUADRILATERAL") {
        return 70;
    }
    if (cellType == "VTK_LAGRANGE_TETRAHEDRON") {
        return 71;
    }
    if (cellType == "VTK_LAGRANGE_HEXAHEDRON") {
        return 72;
    }
    if (cellType == "VTK_LAGRANGE_WEDGE") {
        return 73;
    }
    if (cellType == "VTK_LAGRANGE_PYRAMID") {
        return 74;
    }
    // Bezier elements
    if (cellType == "VTK_BEZIER_CURVE") {
        return 75;
    }
    if (cellType == "VTK_BEZIER_TRIANGLE") {
        return 76;
    }
    if (cellType == "VTK_BEZIER_QUADRILATERAL") {
        return 77;
    }
    if (cellType == "VTK_BEZIER_TETRAHEDRON") {
        return 78;
    }
    if (cellType == "VTK_BEZIER_HEXAHEDRON") {
        return 79;
    }
    if (cellType == "VTK_BEZIER_WEDGE") {
        return 80;
    }
    if (cellType == "VTK_BEZIER_PYRAMID") {
        return 81;
    }

    return -1; // Unknown type
}

// 支持的VTK数据集类型
const static std::unordered_set<std::string> vtkDatasetTypes = {"UNSTRUCTURED_GRID",
                                                                "STRUCTURED_POINTS",
                                                                "STRUCTURED_GRID",
                                                                "POLYDATA",
                                                                "FIELD",
                                                                "RECTILINEAR_GRID"};

// 每种数据集类型的附加信息
const static std::unordered_map<std::string, std::unordered_set<std::string>> vtkDatasetInfos = {
    {"UNSTRUCTURED_GRID", {}            },
    {"STRUCTURED_POINTS",
     {
         "DIMENSIONS",
         "ORIGIN",
         "SPACING",
         "ASPECT_RATIO", // 1.0 和 2.0 版本中 SPACING 的替代方案
     }                                  },
    {"STRUCTURED_GRID",   {"DIMENSIONS"}},
    {"RECTILINEAR_GRID",
     {
         "DIMENSIONS",
         "X_COORDINATES",
         "Y_COORDINATES",
         "Z_COORDINATES",
     }                                  },
};

// VTK中的所有主要部分
const static std::unordered_set<std::string> vtkSections = {"METADATA",
                                                            "DATASET",
                                                            "POINTS",
                                                            "CELLS",
                                                            "POLYGONS",
                                                            "CELL_TYPES",
                                                            "POINT_DATA",
                                                            "CELL_DATA",
                                                            "LOOKUP_TABLE",
                                                            "COLOR_SCALARS",
                                                            "LINES"};

struct VTKInfo {
    using FieldData = std::unordered_map<std::string, Eigen::VectorXd>;

    bool isAscii = false;
    Eigen::VectorXd points;
    Eigen::VectorXi connectivity;
    Eigen::VectorXi offsets;
    Eigen::VectorXi types;
    Eigen::VectorXd normals;
    FieldData pointData;
    FieldData cellDataRaw;
    FieldData fieldData;
    std::unordered_map<std::string, std::string> dataset;
    std::string active;
    std::string section;
    std::vector<std::string> split;
    int numPoints = 0;
    int numItems = 0;
    int numOffsets = 0;
};

std::vector<int> meshToVTKOrder(const std::string &type)
{
    if (type == "wedge") {
        return std::vector<int>{0, 2, 1, 3, 5, 4};
    }
    return std::vector<int>();
}

std::vector<int> meshToVTKOrder(int type)
{
    if (type == 13) {
        return std::vector<int>{0, 2, 1, 3, 5, 4};
    }
    return std::vector<int>();
}

} // namespace TiGER
