#pragma once
#include "mesh_writer.h"

#include "common/exception.hpp"
#include "tools_utils.hpp"

#include <fstream>

#define MPH_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

class MPHWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &param)
    {
        bool binary = param.format() == TiGER::IOFormat::BINARY;

        MPH_CHECK_OPERATION(binary, Error, "COMSOL MPHTXT only supports ASCII format");

        TiGER_TIMER_START(MPHWriter);
        std::string d, b, e, fileName;
        std::ofstream f(path, std::ios::binary);

        MPH_CHECK_OPERATION(!f.is_open(), Error, path);

        // 写入文件头
        f << "# Created by TiGER\n";
        f << "# Major & minor version\n";
        f << "0 1\n"; // 标准版本标识

        // 写入标签
        f << "1 # number of tags\n";
        f << "# Tags\n";
        f << "5 mesh1\n"; // 默认标签

        // 写入对象类型
        f << "1 # number of types\n";
        f << "# Types\n";
        f << "3 obj\n\n"; // 标准对象类型

        // --------- 开始写入网格对象 ----------
        f << "# --------- Object 0 ----------\n\n";
        f << "0 0 1\n"; // 对象头
        f << "4 Mesh # class\n";
        f << "4 # version\n";
        f << "3 # sdim\n";

        writePoints(f, mesh.points);
        writeCells(f, mesh.cells, mesh.cellMi.at("regions"));

        lastWriteTime_ = TiGER_TIMER_END_SEC(MPHWriter);
        return true;
    }

    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(MPHWriter);
        TiGER_ERROR() << "Multi-mesh reading for .stl is not currently supported" << std::endl;
        lastWriteTime_ = TiGER_TIMER_END_SEC(MPHWriter);
        return false;
    }

    std::string about() { return "COMSOL MPHTXT writer (strict format)"; }

private:
    void writePoints(std::ofstream &f, const Eigen::MatrixXd &points)
    {
        f << points.rows() << " # number of mesh vertices\n";
        f << "0 # lowest mesh vertex index\n\n";

        f << "# Mesh vertex coordinates\n";
        for (int i = 0; i < points.rows(); ++i) {
            f << std::setprecision(17) << points(i, 0) << " " << points(i, 1) << " " << points(i, 2)
              << "\n";
        }
        f << "\n";
    }

    void writeCells(std::ofstream &f,
                    const std::vector<CellBlock> &cells,
                    const Eigen::VectorXi &entityIds)
    {
        // 统计各类型单元数量
        std::map<std::string, size_t> typeCounts;
        for (const auto &cell : cells) {
            typeCounts[meshToMPHType.at(cell.type)] += cell.data.size();
        }

        f << typeCounts.size() << " # number of element types\n\n";

        int typeId = 0;
        size_t sum = 0;
        for (const auto &typeName : comsolTypes) {
            if (typeCounts.find(typeName) == typeCounts.end()) {
                continue;
            }

            // 写入类型头
            f << "# Type #" << (typeId++) << "\n";
            f << "3 " << typeName << " # type name\n\n";

            // 查找对应类型的单元数据
            auto it = std::find_if(cells.begin(), cells.end(), [&](const CellBlock &cb) {
                return meshToMPHType.at(cb.type) == typeName;
            });

            if (it != cells.end()) {
                const auto &cell = *it;
                // 写入单元连接关系
                f << cell.data[0].size() << " # number of vertices per element\n";
                f << cell.data.size() << " # number of elements\n";
                f << "# Elements\n";

                for (const auto &indices : cell.data) {
                    for (size_t i = 0; i < indices.size(); ++i) {
                        f << indices[i] << (i == indices.size() - 1 ? "\n" : " ");
                    }
                }

                // 写入几何实体索引
                f << "\n" << cell.data.size() << " # number of geometric entity indices\n";
                f << "# Geometric entity indices\n";
                for (size_t i = sum; i < sum + cell.size(); ++i) {
                    f << entityIds(i) << "\n";
                }
                f << "\n";
                sum += cell.size();
            }
        }
    }

    void writeFieldData(std::ofstream &f,
                        const std::string &name,
                        const Eigen::MatrixXd &data,
                        const std::string &dataType)
    {
        std::string cleanName = name.substr(0, name.find_last_of('_'));
        f << "% Field: \"" << cleanName << "\" (" << dataType << ")\n";
        f << data.rows() << " " << data.cols() << " # numTuples numComponents\n";

        for (int i = 0; i < data.rows(); ++i) {
            for (int j = 0; j < data.cols(); ++j) {
                f << std::setprecision(17) << data(i, j) << (j == data.cols() - 1 ? "\n" : " ");
            }
        }
        f << "\n";
    }

    const std::vector<std::string> comsolTypes = {"vtx", "edg", "tri", "quad", "tet", "hex"};
    const std::unordered_map<std::string, std::string> meshToMPHType{
        {"line",       "edg" },
        {"triangle",   "tri" },
        {"quad",       "quad"},
        {"tetra",      "tet" },
        {"hexahedron", "hex" }
    };
};
} // namespace TiGER
