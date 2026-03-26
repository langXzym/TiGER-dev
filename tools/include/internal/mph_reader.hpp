#pragma once
#include "mesh_reader.h"

#include "common/exception.hpp"
#include "list_to_matrix.hpp"
#include "tools_utils.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <unordered_map>

#define MPH_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

class MPHReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh, const TiGER::IOParameters &args) override
    {
        TiGER_TIMER_START(MPHReader);
        std::ifstream f(path);
        MPH_CHECK_OPERATION(!f.is_open(), Error, path);

        std::string line;
        int objectCount = 0;

        // 跳过初始注释行
        while (std::getline(skipEmptyLines(f), line)) {
            if (line.find("# --------- Object") != std::string::npos) {
                objectCount++;
                break;
            }
        }

        // 读取对象头
        std::getline(skipEmptyLines(f), line);
        // 读取类和版本
        std::getline(skipEmptyLines(f), line); // "4 Mesh # class"
        std::getline(skipEmptyLines(f), line); // 版本行
        std::getline(skipEmptyLines(f), line); // sdim行

        readPoints(f, mesh.points);

        std::vector<int> entityIds;
        readCells(f, mesh.cells, entityIds);
        TiGER::listToMatrix(entityIds, mesh.cellMi["id"]);

        lastReadTime_ = TiGER_TIMER_END_SEC(MPHReader);
    }

    void read(const std::string &path, std::vector<TiGER::Mesh> &meshes) override
    {
        TiGER_TIMER_START(MPHReader);
        TiGER_ERROR() << "Multi-mesh reading for .mph is not currently supported" << std::endl;
        lastReadTime_ = TiGER_TIMER_END_SEC(MPHReader);
    }

    std::string about() override { return "COMSOL MPHTXT reader"; }

private:
    // 辅助函数：过滤空行
    std::istream &skipEmptyLines(std::istream &is)
    {
        std::string line;
        while (std::getline(is, line)) {
            if (!line.empty() && line.find_first_not_of(" \t") != std::string::npos) {
                static std::stringstream ss;
                ss.clear();
                ss.str(line);
                return ss;
            }
        }
        return is;
    }

    void readPoints(std::istream &f, Eigen::MatrixX3d &points)
    {
        std::string line;
        // 读取顶点数量
        std::getline(skipEmptyLines(f), line);
        size_t numPoints = std::stoi(line.substr(0, line.find(' ')));

        // 跳过最低索引行
        std::getline(skipEmptyLines(f), line);
        std::getline(skipEmptyLines(f), line);

        // 读取坐标
        points.resize(numPoints, 3);
        for (size_t i = 0; i < numPoints; ++i) {
            std::getline(skipEmptyLines(f), line);
            std::stringstream ss(line);
            ss >> points(i, 0) >> points(i, 1) >> points(i, 2);
        }
    }

    void readCells(std::istream &f, std::vector<CellBlock> &cells, std::vector<int> &entityIds)
    {
        std::string line;
        // 读取单元类型数量
        std::getline(skipEmptyLines(f), line);
        size_t numCellTypes = std::stoi(line.substr(0, line.find(' ')));

        for (size_t t = 0; t < numCellTypes; ++t) {
            // 跳过类型注释行
            std::getline(skipEmptyLines(f), line);
            // 读取类型名称
            std::getline(skipEmptyLines(f), line);
            auto tokens = TiGER::splitString(line);

            // 映射为内部类型名
            std::string internalType = mphToMeshType.at(tokens[1]);

            // 读取单元信息
            std::getline(skipEmptyLines(f), line);
            size_t vertsPerElement = std::stoi(line.substr(0, line.find(' ')));

            std::getline(skipEmptyLines(f), line);
            size_t numElements = std::stoi(line.substr(0, line.find(' ')));

            // 跳过 "Elements" 注释
            std::getline(skipEmptyLines(f), line);

            // 创建单元块
            CellBlock block;
            block.type = internalType;
            block.data.resize(numElements, std::vector<int>(vertsPerElement));

            // 读取单元连接
            for (size_t i = 0; i < numElements; ++i) {
                std::getline(skipEmptyLines(f), line);
                std::stringstream ss(line);
                for (size_t j = 0; j < vertsPerElement; ++j) {
                    ss >> block.data[i][j];
                }
            }
            if (tokens[1] == "tri" || tokens[1] == "quad" || tokens[1] == "tet" ||
                tokens[1] == "hex") {
                cells.push_back(block);
            }

            // 读取几何实体索引
            std::getline(skipEmptyLines(f), line); // 索引数量行
            // 跳过 "Geometric entity indices" 注释
            std::getline(skipEmptyLines(f), line);
            // 暂存但跳过索引数据（不存入mesh）
            for (size_t i = 0; i < numElements; ++i) {
                std::getline(skipEmptyLines(f), line);
                if (tokens[1] == "tri" || tokens[1] == "quad" || tokens[1] == "tet" ||
                    tokens[1] == "hex") {
                    entityIds.push_back(std::stoi(line));
                }
            }
        }
    }

    const std::unordered_map<std::string, std::string> mphToMeshType{
        {"vtx",  "vertex"    },
        {"edg",  "line"      },
        {"tri",  "triangle"  },
        {"quad", "quad"      },
        {"tet",  "tetra"     },
        {"hex",  "hexahedron"}
    };
};
} // namespace TiGER
