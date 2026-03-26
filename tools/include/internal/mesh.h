#pragma once
#include "common/boundary_condition_map.hpp"
#include "logger.hpp"

#include <Eigen/Dense>

#include <iostream>
#include <unordered_map>

namespace TiGER {

const std::unordered_map<std::string, int> topologicalDimension = {
    {"line",                       1},
    {"polygon",                    2},
    {"triangle",                   2},
    {"quad",                       2},
    {"polyhedron",                 3},
    {"tetra",                      3},
    {"hexahedron",                 3},
    {"wedge",                      3},
    {"pyramid",                    3},
    {"line3",                      1},
    {"triangle6",                  2},
    {"quad9",                      2},
    {"tetra10",                    3},
    {"hexahedron27",               3},
    {"wedge18",                    3},
    {"pyramid14",                  3},
    {"vertex",                     0},
    {"quad8",                      2},
    {"hexahedron20",               3},
    {"triangle10",                 2},
    {"triangle15",                 2},
    {"triangle21",                 2},
    {"line4",                      1},
    {"line5",                      1},
    {"line6",                      1},
    {"tetra20",                    3},
    {"tetra35",                    3},
    {"tetra56",                    3},
    {"quad16",                     2},
    {"quad25",                     2},
    {"quad36",                     2},
    {"triangle28",                 2},
    {"triangle36",                 2},
    {"triangle45",                 2},
    {"triangle55",                 2},
    {"triangle66",                 2},
    {"quad49",                     2},
    {"quad64",                     2},
    {"quad81",                     2},
    {"quad100",                    2},
    {"quad121",                    2},
    {"line7",                      1},
    {"line8",                      1},
    {"line9",                      1},
    {"line10",                     1},
    {"line11",                     1},
    {"tetra84",                    3},
    {"tetra120",                   3},
    {"tetra165",                   3},
    {"tetra220",                   3},
    {"tetra286",                   3},
    {"wedge40",                    3},
    {"wedge75",                    3},
    {"hexahedron64",               3},
    {"hexahedron125",              3},
    {"hexahedron216",              3},
    {"hexahedron343",              3},
    {"hexahedron512",              3},
    {"hexahedron729",              3},
    {"hexahedron1000",             3},
    {"wedge126",                   3},
    {"wedge196",                   3},
    {"wedge288",                   3},
    {"wedge405",                   3},
    {"wedge550",                   3},
    {"VTK_LAGRANGE_CURVE",         1},
    {"VTK_LAGRANGE_TRIANGLE",      2},
    {"VTK_LAGRANGE_QUADRILATERAL", 2},
    {"VTK_LAGRANGE_TETRAHEDRON",   3},
    {"VTK_LAGRANGE_HEXAHEDRON",    3},
    {"VTK_LAGRANGE_WEDGE",         3},
    {"VTK_LAGRANGE_PYRAMID",       3}
};



// 单元块结构体
struct CellBlock {
    std::string type;
    std::vector<std::vector<int>> data;
    int dim;
    std::vector<std::string> tags;

    CellBlock() {}

    CellBlock(const std::string &cellType,
              const std::vector<std::vector<int>> &cellData,
              const std::vector<std::string> &cellTags = {})
        : type(cellType)
        , data(cellData)
        , tags(cellTags)
    {
        auto it = topologicalDimension.find(type);
        if (it != topologicalDimension.end()) {
            dim = it->second;
        } else {
            TiGER_WARNING() << "Unknown cell type: " << type << "." << std::endl;
        }
    }

    CellBlock(const CellBlock& cb2)
        : type(cb2.type)
        , data(cb2.data)
        , tags(cb2.tags)
        , dim(cb2.dim)
    {}

    size_t size() const { return data.size(); }
};

struct Mesh {
    Eigen::MatrixX3d points;
    std::vector<CellBlock> cells;

    // 属性数据
    std::unordered_map<std::string, Eigen::MatrixXd> pntMd;
    std::unordered_map<std::string, Eigen::MatrixXi> pntMi;

    std::unordered_map<std::string, Eigen::MatrixXd> cellMd;
    std::unordered_map<std::string, Eigen::MatrixXi> cellMi;

    std::unordered_map<std::string, Eigen::MatrixXd> fieldMd;
    std::unordered_map<std::string, Eigen::MatrixXi> fieldMi;

    TiGER::BoundaryConditionMap bcMap;

    std::string name;
};
} // namespace TiGER
