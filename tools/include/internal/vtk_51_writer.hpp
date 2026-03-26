#pragma once

#include "internal/tools_utils.hpp"
#include "mesh_writer.h"
#include "vtk_common.h"

#include <fstream>
#include <numeric>
#include <string>

namespace TiGER {
// 依据 https://vtk.org/wp-content/uploads/2015/04/file-formats.pdf
class VTK51Writer : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(VTK51Writer);

        std::ofstream f(path, std::ios::binary);
        f << std::fixed << std::setprecision(16);
        VTK_CHECK_OPERATION(!f.is_open(), Error, path);

        bool binary = param.format() == TiGER::IOFormat::BINARY;

        f << "# vtk DataFile Version 5.1" << "\n";
        f << "written by TiGER" << "\n";
        f << (binary ? "BINARY" : "ASCII") << "\n";
        f << "DATASET UNSTRUCTURED_GRID" << "\n";

        writePoints(f, mesh.points, binary);
        writeCells(f, mesh.cells, binary);

        // Write point data
        if (!mesh.pntMd.empty() || !mesh.pntMi.empty()) {
            f << "POINT_DATA " << mesh.points.rows() << "\n";
            f << "FIELD FieldData " << mesh.pntMd.size() + mesh.pntMi.size() << "\n";
            for (auto it = mesh.pntMd.begin(); it != mesh.pntMd.end(); ++it) {
                const auto &name = it->first;
                const auto &data = it->second;
                writeFieldData(f, name, data, binary, "double");
            }
            for (auto it = mesh.pntMi.begin(); it != mesh.pntMi.end(); ++it) {
                const std::string &name = it->first;
                const auto &data = it->second;
                writeFieldData(f, name, data, binary, "int");
            }
        }

        // Write cell data
        if (!mesh.cellMd.empty() || !mesh.cellMi.empty()) {
            size_t cellNums = 0;
            for (const auto &cb : mesh.cells) {
                cellNums += cb.data.size();
            }
            f << "CELL_DATA " << cellNums << "\n";

            int filedNums = 0;
            for (auto it = mesh.cellMd.begin(); it != mesh.cellMd.end(); ++it) {
                const auto &name = it->first;
                const auto &data = it->second;
                if (cellNums != data.rows()) {
                    TiGER_WARNING()
                        << "The number of " << name
                        << " does not match the total number of cells, writing has been skipped.";
                } else {
                    filedNums += 1;
                }
            }
            for (auto it = mesh.cellMi.begin(); it != mesh.cellMi.end(); ++it) {
                const auto &name = it->first;
                const auto &data = it->second;
                if (cellNums != data.rows()) {
                    TiGER_WARNING()
                        << "The number of " << name
                        << " does not match the total number of cells, writing has been skipped.";
                } else {
                    filedNums += 1;
                }
            }
            f << "FIELD FieldData " << filedNums << "\n";
            for (auto it = mesh.cellMd.begin(); it != mesh.cellMd.end(); ++it) {
                const auto &name = it->first;
                const auto &data = it->second;
                if (cellNums == data.rows()) {
                    writeFieldData(f, name, data, binary, "double");
                }
            }
            for (auto it = mesh.cellMi.begin(); it != mesh.cellMi.end(); ++it) {
                const auto &name = it->first;
                const auto &data = it->second;
                if (cellNums == data.rows()) {
                    writeFieldData(f, name, data, binary, "int");
                }
            }
        }

        // Write field data
        if (!mesh.fieldMd.empty() || !mesh.fieldMi.empty()) {
            f << "FIELD FieldData " << mesh.fieldMd.size() + mesh.fieldMi.size() << "\n";
            for (auto it = mesh.fieldMd.begin(); it != mesh.fieldMd.end(); ++it) {
                const auto &name = it->first;
                const auto &data = it->second;
                writeFieldData(f, name, data, binary, "double");
            }
            for (auto it = mesh.fieldMi.begin(); it != mesh.fieldMi.end(); ++it) {
                const auto &name = it->first;
                const auto &data = it->second;
                writeFieldData(f, name, data, binary, "int");
            }
        }

        lastWriteTime_ = TiGER_TIMER_END_SEC(VTK51Writer);
        return true;
    }

    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(VTK51Writer);
        TiGER_ERROR() << "Multi-mesh reading for .vtk is not currently supported" << std::endl;
        lastWriteTime_ = TiGER_TIMER_END_SEC(VTK51Writer);
        return false;
    }

    std::string about() { return "write vtk5.1"; }

private:
    void writePoints(std::ofstream &f, const Eigen::MatrixXd &points, bool binary)
    {
        f << "POINTS " << points.rows() << " double" << "\n";
        if (binary) {
            for (int i = 0; i < points.rows(); ++i) {
                for (int j = 0; j < 3; ++j) {
                    double val = points(i, j);
                    char *bytes = reinterpret_cast<char *>(&val);
                    std::reverse(bytes, bytes + sizeof(double));
                    f.write(bytes, sizeof(double));
                }
            }
        } else {
            size_t k = 0;
            for (int i = 0; i < points.rows(); ++i) {
                for (int j = 0; j < 3; ++j) {
                    f << points(i, j) << " \n"[(++k) % 9 == 0];
                }
            }
            if (k % 9) {
                f << "\n";
            }
        }
        f << "\n";
    }

    void writeCells(std::ofstream &f, const std::vector<CellBlock> &cells, bool binary)
    {
        size_t totalNumCells = 0;
        size_t totalNumIdx = 0;

        for (const auto &cell : cells) {
            totalNumCells += cell.data.size();
            totalNumIdx += cell.data.size() * (cell.data[0].size() + 1);
        }

        f << "CELLS " << totalNumCells << " " << totalNumIdx << "\n";

        // 计算offsets
        std::vector<int32_t> offsets(1, 0);
        size_t k = 0;
        for (const auto &cellBlock : cells) {
            size_t m = cellBlock.data.size();
            size_t n = cellBlock.data[0].size();
            for (size_t i = 1; i <= m; ++i) {
                offsets.emplace_back(static_cast<int32_t>(k + i * n));
            }
            k = offsets.back();
        }

        // 写入OFFSETS
        f << "OFFSETS vtktypeint32" << "\n";
        if (binary) {
            std::transform(offsets.begin(), offsets.end(), offsets.begin(), TiGER::htonl);
            f.write(reinterpret_cast<const char *>(offsets.data()),
                    offsets.size() * sizeof(int32_t));
        } else {
            size_t k = 0;
            for (auto off : offsets) {
                f << off << " \n"[(++k) % 9 == 0];
            }
            if (k % 9) {
                f << "\n";
            }
        }
        f << "\n";

        // 写入CONNECTIVITY
        f << "CONNECTIVITY vtktypeint32" << "\n";
        if (binary) {
            // 计算总大小并预分配空间
            size_t num = 0;
            for (const auto &cellBlock : cells) {
                num += cellBlock.data.size() * cellBlock.data[0].size();
            }
            std::vector<int32_t> conn;
            conn.reserve(num);

            // 收集所有数据
            for (const auto &cellBlock : cells) {
                auto cellIdx = TiGER::meshToVTKOrder(cellBlock.type);
                if (!cellIdx.empty()) {
                    for (auto &row : cellBlock.data) {
                        for (size_t i = 0; i < row.size(); ++i) {
                            conn.push_back(row[cellIdx[i]]);
                        }
                    }
                } else {
                    for (const auto &row : cellBlock.data) {
                        for (auto val : row) {
                            conn.push_back(val);
                        }
                    }
                }
            }

            // 转换字节序并写入
            std::transform(conn.begin(), conn.end(), conn.begin(), TiGER::htonl);
            f.write(reinterpret_cast<const char *>(conn.data()), conn.size() * sizeof(int32_t));
        } else {
            size_t k = 0;
            for (const auto &cellBlock : cells) {
                auto cellIdx = TiGER::meshToVTKOrder(cellBlock.type);
                for (const auto &row : cellBlock.data) {
                    if (!cellIdx.empty()) {
                        for (size_t i = 0; i < row.size(); ++i) {
                            f << row[cellIdx[i]] << " \n"[(++k) % 9 == 0];
                        }
                    } else {
                        for (auto val : row) {
                            f << val << " \n"[(++k) % 9 == 0];
                        }
                    }
                }
            }
            if (k % 9) {
                f << "\n";
            }
        }
        f << "\n";

        // 写入CELL_TYPES
        f << "CELL_TYPES " << totalNumCells << "\n";
        if (binary) {
            std::vector<int32_t> types;
            types.reserve(totalNumCells);

            // 收集所有类型数据
            for (const auto &c : cells) {
                int32_t vtkType = TiGER::getMeshIOToVtkType(c.type);
                for (size_t i = 0; i < c.data.size(); ++i) {
                    types.push_back(vtkType);
                }
            }

            // 转换字节序并写入
            std::transform(types.begin(), types.end(), types.begin(), TiGER::htonl);
            f.write(reinterpret_cast<const char *>(types.data()), types.size() * sizeof(int32_t));
        } else {
            for (const auto &c : cells) {
                int vtkType = TiGER::getMeshIOToVtkType(c.type);
                for (size_t i = 0; i < c.data.size(); ++i) {
                    f << vtkType << "\n";
                }
            }
        }
        f << "\n";
    }

    // Template function for writing field data of different types
    template <typename Derived>
    void writeFieldData(std::ofstream &f,
                        std::string name,
                        const Eigen::MatrixBase<Derived> &values,
                        bool binary,
                        std::string type)
    {
        int numComponents = values.cols();
        int numTuples = values.rows();

        f << name << " " << numComponents << " " << numTuples << " " << type << "\n";
        if (binary) {
            for (int i = 0; i < numTuples; ++i) {
                for (int j = 0; j < numComponents; ++j) {
                    auto val = values(i, j);
                    if constexpr (std::is_same_v<typename Derived::Scalar, double>) {
                        char *bytes = reinterpret_cast<char *>(&val);
                        std::reverse(bytes, bytes + sizeof(double));
                        f.write(bytes, sizeof(double));
                    } else if constexpr (std::is_same_v<typename Derived::Scalar, float>) {
                        char *bytes = reinterpret_cast<char *>(&val);
                        std::reverse(bytes, bytes + sizeof(float));
                        f.write(bytes, sizeof(float));
                    } else if constexpr (std::is_same_v<typename Derived::Scalar, int>) {
                        int32_t bigVal = TiGER::htonl(static_cast<int32_t>(val));
                        f.write(reinterpret_cast<const char *>(&bigVal), sizeof(int32_t));
                    }
                }
            }
        } else {
            size_t k = 0;
            for (int i = 0; i < numTuples; ++i) {
                for (int j = 0; j < numComponents; ++j) {
                    f << values(i, j) << " \n"[(++k) % 9 == 0];
                }
            }
            if (k % 9) {
                f << "\n";
            }
        }
        f << "\n";
    }
};
} // namespace TiGER
