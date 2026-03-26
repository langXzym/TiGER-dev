#pragma once

#include "internal/tools_utils.hpp"
#include "mesh_writer.h"
#include "path_info.h"
#include "vtk_common.h"

#include <fstream>
#include <numeric>

namespace TiGER {
// 依据 https://vtk.org/wp-content/uploads/2015/04/file-formats.pdf
class VTK42Writer : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(VTK42Writer);

        std::ofstream f(path, std::ios::binary);
        f << std::fixed << std::setprecision(16);

        bool binary = args.format() == TiGER::IOFormat::BINARY;

        f << "# vtk DataFile Version 4.2" << "\n";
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
                const auto &name = it->first;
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

        if (!mesh.fieldMd.empty() || !mesh.fieldMi.empty()) {
            f << "FIELD FieldData " << mesh.fieldMd.size() + mesh.fieldMi.size() << "\n";
            for (auto it = mesh.fieldMd.begin(); it != mesh.fieldMd.end(); ++it) {
                const std::string &name = it->first;
                const auto &data = it->second;
                writeFieldData(f, name, data, binary, "double");
            }
            for (auto it = mesh.fieldMi.begin(); it != mesh.fieldMi.end(); ++it) {
                const std::string &name = it->first;
                const auto &data = it->second;
                writeFieldData(f, name, data, binary, "int");
            }
        }

        lastWriteTime_ = TiGER_TIMER_END_SEC(VTK42Writer);
        return true;
    }

    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(VTK42Writer);
        TiGER_ERROR() << "Multi-mesh reading for .vtk is not currently supported" << std::endl;
        lastWriteTime_ = TiGER_TIMER_END_SEC(VTK42Writer);
        return false;
    }

    std::string about() { return "write vtk4.2"; }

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
                    f << points(i, j) << " \n"[j == 2];
                }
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
        if (binary) {
            std::vector<int32_t> data(totalNumIdx);
            int32_t cur = 0;
            for (auto cell : cells) {
                int n = cell.data[0].size();
                if (cell.type == "wedge") {
                    std::swap(cell.data[1], cell.data[2]);
                    std::swap(cell.data[4], cell.data[5]);
                }
                for (const auto &cellData : cell.data) {
                    data[cur++] = n;
                    for (int idx : cellData) {
                        data[cur++] = idx;
                    }
                }
            }
            std::transform(data.begin(), data.end(), data.begin(), TiGER::htonl);
            f.write(reinterpret_cast<const char *>(&data), sizeof(int32_t) * totalNumIdx);
        } else {
            for (const auto &cell : cells) {
                size_t n = cell.data[0].size();
                for (const auto &cellData : cell.data) {
                    f << n;
                    for (int idx : cellData) {
                        f << " " << idx;
                    }
                    f << "\n";
                }
            }
        }
        f << "\n";

        f << "CELL_TYPES " << totalNumCells << "\n";
        if (binary) {
            std::vector<int32_t> types;
            for (const auto &cell : cells) {
                types.insert(types.end(), cells.size(), TiGER::getMeshIOToVtkType(cell.type));
            }
            std::transform(types.begin(), types.end(), types.begin(), TiGER::htonl);
            f.write(reinterpret_cast<const char *>(&types), sizeof(int32_t) * totalNumCells);
        } else {
            for (const auto &cell : cells) {
                int vtkType = TiGER::getMeshIOToVtkType(cell.type);
                for (size_t i = 0; i < cell.data.size(); ++i) {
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
            for (int i = 0; i < numTuples; ++i) {
                for (int j = 0; j < numComponents; ++j) {
                    f << values(i, j) << " \n"[j + 1 == numComponents];
                }
            }
        }
        f << "\n";
    }
};
} // namespace TiGER
