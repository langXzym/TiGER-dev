#pragma once

#include "mesh_reader.h"
#include "parallel_for.hpp"
#include "tools_utils.hpp"
#include "vtk_common.h"

#include <fstream>
#include <map>
#include <numeric>
#include <unordered_set>

namespace TiGER {

// 依据 https://vtk.org/wp-content/uploads/2015/04/file-formats.pdf
class VTK51Reader : public MeshReader {
public:
    const std::unordered_map<std::string, std::string> vtkToTypeName = {
        {"float",         "float"    },
        {"double",        "double"   },
        {"int",           "int"      },
        {"vtktypeint8",   "int8_t"   },
        {"vtktypeint16",  "int16_t"  },
        {"vtktypeint32",  "int32_t"  },
        {"vtktypeint64",  "int64_t"  },
        {"vtktypeuint8",  "uint8_t"  },
        {"vtktypeuint16", "uint16_t" },
        {"vtktypeuint32", "uint32_t" },
        {"vtktypeuint64", "uint64_t" },
        {"vtkidtype",     "long long"}
    };
    const std::unordered_set<std::string> specialCells = {"polygon",
                                                          "VTK_LAGRANGE_CURVE",
                                                          "VTK_LAGRANGE_TRIANGLE",
                                                          "VTK_LAGRANGE_QUADRILATERAL",
                                                          "VTK_LAGRANGE_TETRAHEDRON",
                                                          "VTK_LAGRANGE_HEXAHEDRON",
                                                          "VTK_LAGRANGE_WEDGE",
                                                          "VTK_LAGRANGE_PYRAMID"};

    void read(const std::string &path, TiGER::Mesh &mesh, const TiGER::IOParameters &args) override
    {
        TiGER_TIMER_START(VTK51Reader);

        std::ifstream f(path, std::ios::binary);
        VTK_CHECK_OPERATION(!f.is_open(), Error, path);

        std::string line;

        VTK_CHECK_OPERATION(!std::getline(f, line), FormatError, "Empty VTK file.");
        line = TiGER::trim(line);

        // 检查VTK头
        VTK_CHECK_OPERATION(line.compare(0, 22, "# vtk DataFile Version") != 0,
                            FormatError,
                            "Illegal VTK header.");
        mesh = readBuffer(f);

        lastReadTime_ = TiGER_TIMER_END_SEC(VTK51Reader);
    }

    void read(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER_TIMER_START(VTK51Reader);
        TiGER_ERROR() << "Multi-mesh reading for .vtk is not currently supported" << std::endl;
        lastReadTime_ = TiGER_TIMER_END_SEC(VTK51Reader);
    }

    std::string about() override { return "VTK 5.1"; }

private:
    TiGER::Mesh readBuffer(std::ifstream &f)
    {
        TiGER::VTKInfo info;

        // 跳过标题注释
        std::string line;
        std::getline(f, line);

        // 读取数据类型（ASCII/BINARY）
        std::getline(f, line);
        auto dtype = toUpper(line);
        if (dtype.find("ASCII") != std::string::npos) {
            info.isAscii = true;
        } else if (dtype.find("BINARY") != std::string::npos) {
            info.isAscii = false;
        } else {
            VTK_CHECK_OPERATION(true, FormatError, "Unknown VTK data type '" + line + "'.");
        }

        while (std::getline(f, line)) {
            line = trim(line);
            if (line.empty()) {
                continue;
            }

            info.split = splitString(line);
            info.section = toUpper(info.split[0]);
            if (TiGER::vtkSections.count(info.section)) {
                readSection(f, info);
            } else {
                readSubsection(f, info);
            }
        }

        checkMesh(info);

        return convertToMesh(info);
    }

    void checkMesh(TiGER::VTKInfo &info)
    {
        const std::string &datasetType = info.dataset.at("type");
        if (datasetType == "UNSTRUCTURED_GRID") {
            VTK_CHECK_OPERATION(info.connectivity.size() == 0,
                                FormatError,
                                "Required section CELLS not found.");
            VTK_CHECK_OPERATION(info.types.size() == 0,
                                FormatError,
                                "Required section types not found.");
        } else if (datasetType == "STRUCTURED_POINTS") {
            const auto &dim = splitString<int>(info.dataset.at("DIMENSIONS"));
            const auto &ori = splitString<double>(info.dataset.at("ORIGIN"));

            std::string spa;
            if (info.dataset.count("SPACING")) {
                spa = info.dataset.at("SPACING");
            } else {
                spa = info.dataset.at("ASPECT_RATIO");
            }

            std::vector<std::vector<double>> axis(3);
            for (int i = 0; i < 3; ++i) {
                axis[i].resize(dim[i]);
                for (int j = 0; j < dim[i]; ++j) {
                    axis[i][j] = ori[i] + j * spa[i];
                }
            }
            info.points = generatePoints(axis);
            generateCells(dim, info.connectivity, info.types);
        } else if (datasetType == "RECTILINEAR_GRID") {
            const auto &dim = splitString<int>(info.dataset.at("DIMENSIONS"));
            std::vector<std::vector<double>> axis = {
                splitString<double>(info.dataset.at("X_COORDINATES")),
                splitString<double>(info.dataset.at("Y_COORDINATES")),
                splitString<double>(info.dataset.at("Z_COORDINATES"))};
            info.points = generatePoints(axis);
            generateCells(dim, info.connectivity, info.types);
        } else if (datasetType == "STRUCTURED_GRID") {
            const auto &dim = splitString<int>(info.dataset.at("DIMENSIONS"));
            generateCells(dim, info.connectivity, info.types);
        }
    }

    Eigen::VectorXd generatePoints(const std::vector<std::vector<double>> &axis)
    {
        size_t nx = axis[0].size();
        size_t ny = axis[1].size();
        size_t nz = axis[2].size();

        Eigen::VectorXd points(nx * ny * nz * 3);
        for (size_t k = 0, idx = 0; k < nz; ++k) {
            for (size_t j = 0; j < ny; ++j) {
                for (size_t i = 0; i < nx; ++i) {
                    points[idx++] = axis[0][i];
                    points[idx++] = axis[1][j];
                    points[idx++] = axis[2][k];
                }
            }
        }

        return points;
    }

    void generateCells(const std::vector<int> &dim,
                       Eigen::VectorXi &connectivity,
                       Eigen::VectorXi &types)
    {
        // 计算有效维度 (去掉为1的维度)
        std::vector<int> eleDim;
        for (int d : dim) {
            if (d > 1) {
                eleDim.emplace_back(d - 1);
            }
        }

        // 计算单元总数
        int eleNo = 1;
        for (int d : eleDim) {
            eleNo *= d;
        }

        int spatialDim = eleDim.size();
        if (spatialDim == 1) {
            // 1D - 线单元
            connectivity.resize(eleNo * 3);
            types.conservativeResizeLike(Eigen::VectorXi::Constant(eleNo, 3)); // VTK_LINE

            for (int i = 0; i < eleNo; ++i) {
                connectivity[i * 3] = 2;         // 每个单元2个点
                connectivity[i * 3 + 1] = i;     // 第一个点
                connectivity[i * 3 + 2] = i + 1; // 第二个点
            }
        } else if (spatialDim == 2) {
            // 2D - 四边形单元
            connectivity.resize(eleNo * 5);
            types.conservativeResizeLike(Eigen::VectorXi::Constant(eleNo, 9)); // VTK_QUAD

            int nx = eleDim[0];
            int ny = eleDim[1];
            for (int i = 0; i < eleNo; ++i) {
                int x = i % nx;
                int y = i / nx;

                connectivity[i * 5] = 4;                              // 每个单元4个点
                connectivity[i * 5 + 1] = y * (nx + 1) + x;           // 左下
                connectivity[i * 5 + 2] = y * (nx + 1) + x + 1;       // 右下
                connectivity[i * 5 + 3] = (y + 1) * (nx + 1) + x + 1; // 右上
                connectivity[i * 5 + 4] = (y + 1) * (nx + 1) + x;     // 左上
            }
        } else if (spatialDim == 3) {
            // 3D - 六面体单元
            connectivity.resize(eleNo * 9);
            types.conservativeResizeLike(Eigen::VectorXi::Constant(eleNo, 12)); // VTK_HEXAHEDRON

            int nx = eleDim[0];
            int ny = eleDim[1];
            int nz = eleDim[2];
            int nxy = (nx + 1) * (ny + 1);

            for (int i = 0; i < eleNo; ++i) {
                int x = i % nx;
                int y = (i / nx) % ny;
                int z = i / (nx * ny);

                connectivity[i * 9] = 8; // 每个单元8个点

                // 底面四个点
                int base = z * nxy + y * (nx + 1) + x;
                connectivity[i * 9 + 1] = base;                // 后左下
                connectivity[i * 9 + 2] = base + 1;            // 后右下
                connectivity[i * 9 + 3] = base + (nx + 1) + 1; // 后右上
                connectivity[i * 9 + 4] = base + (nx + 1);     // 后左上

                // 顶面四个点
                base += nxy;
                connectivity[i * 9 + 5] = base;                // 前左下
                connectivity[i * 9 + 6] = base + 1;            // 前右下
                connectivity[i * 9 + 7] = base + (nx + 1) + 1; // 前右上
                connectivity[i * 9 + 8] = base + (nx + 1);     // 前左上
            }
        } else {
            VTK_CHECK_OPERATION(true,
                                FormatError,
                                "Unsupported spatial dimension: " + std::to_string(spatialDim));
        }
    }

    TiGER::Mesh convertToMesh(const TiGER::VTKInfo &info)
    {
        TiGER::Mesh mesh;
        std::unordered_map<std::string, std::vector<std::vector<int>>> cells;
        if (info.types.size() == 0) { // 如果 types 为空说明全部 DATASET 被设置为了 POLYDATA
            for (int i = 0; i < info.offsets.size() - 1; ++i) {
                int l = info.offsets(i);
                int r = info.offsets(i + 1);
                std::vector<int> cell(r - l);
                for (int j = l; j < r; ++j) {
                    cell[j - l] = info.connectivity(j);
                }
                cells["polygon"].emplace_back(cell);
            }
        } else {
            for (int i = 0; i < info.offsets.size() - 1; ++i) {
                int l = info.offsets(i);
                int r = info.offsets(i + 1);

                const std::string cellType = getVTKCellTypeName(info.types[i]);
                bool isSpecial = specialCells.count(cellType);

                std::vector<int> cell(r - l + 1);
                for (int j = l; j < r; ++j) {
                    cell[j - l] = info.connectivity(j);
                }
                if (info.types[i] == 13) { // VTK_QUADRATIC_TETRA 的特殊处理
                    std::swap(cell[1], cell[2]);
                    std::swap(cell[4], cell[5]);
                }
                cells[cellType].push_back(cell);
            }
        }
        for (auto it = cells.begin(); it != cells.end(); ++it) {
            const auto &name = it->first;
            const auto &data = it->second;
            mesh.cells.emplace_back(name, data);
        }

        // 处理 cellData
        size_t cellNum = info.types.size() == 0 ? cells["polygon"].size() : info.types.size();
        for (const auto &iter : info.cellDataRaw) {
            size_t pos = iter.first.rfind('_');
            const auto &name = iter.first.substr(0, pos);
            const auto &type = iter.first.substr(pos + 1);
            const auto &data = iter.second;

            size_t dataPerCell = data.size() / cellNum;
            Eigen::MatrixXd matrix(cellNum, dataPerCell);
            for (size_t i = 0; i < cellNum; ++i) {
                for (size_t j = 0; j < dataPerCell; ++j) {
                    matrix(i, j) = data[i * dataPerCell + j];
                }
            }
            if (type == "int") {
                mesh.cellMi[name] = matrix.cast<int>();
            } else {
                mesh.cellMd[name] = matrix;
            }
        }

        for (const auto &iter : info.fieldData) {
            size_t pos = iter.first.rfind('_');
            const auto &name = iter.first.substr(0, pos);
            const auto &type = iter.first.substr(pos + 1);
            const auto &data = iter.second;

            size_t dataPerCell = data.size() / cellNum;
            Eigen::MatrixXd matrix(cellNum, dataPerCell);
            for (size_t i = 0; i < cellNum; ++i) {
                for (size_t j = 0; j < dataPerCell; ++j) {
                    matrix(i, j) = data[i * dataPerCell + j];
                }
            }
            if (type == "int") {
                mesh.fieldMi[name] = matrix.cast<int>();
            } else {
                mesh.fieldMd[name] = matrix;
            }
        }

        int numPoints = info.points.size() / 3;
        mesh.points.resize(numPoints, 3);
        TiGER::parallelFor(0, numPoints * 3, [&](int i) {
            mesh.points(i / 3, i % 3) = info.points(i);
        });
        for (const auto &iter : info.pointData) {
            size_t pos = iter.first.rfind('_');
            const auto &name = iter.first.substr(0, pos);
            const auto &type = iter.first.substr(pos + 1);
            const auto &data = iter.second;

            size_t dataPerPoint = data.size() / numPoints;
            Eigen::MatrixXd matrix(numPoints, dataPerPoint);
            for (size_t i = 0; i < numPoints; ++i) {
                for (size_t j = 0; j < dataPerPoint; ++j) {
                    matrix(i, j) = data[i * dataPerPoint + j];
                }
            }
            if (type == "int") {
                mesh.pntMi[name] = matrix.cast<int>();
            } else {
                mesh.pntMd[name] = matrix;
            }
        }

        return mesh;
    }

    void readSection(std::ifstream &f, VTKInfo &info)
    {
        if (info.section == "METADATA") {
            skipField(f);
        } else if (info.section == "DATASET") {
            info.active = "DATASET";
            info.dataset["type"] = toUpper(info.split[1]);
            VTK_CHECK_OPERATION(!TiGER::vtkDatasetTypes.count(info.dataset["type"]),
                                FormatError,
                                "Unsupported VTK dataset type: " + info.dataset["type"]);
        } else if (info.section == "POINTS") {
            info.active = "POINTS";
            info.numPoints = std::stoi(info.split[1]);
            std::string dtype = TiGER::toLower(info.split[2]);
            info.points = readPoints(f, dtype, info);
        } else if (info.section == "CELLS") {
            info.active = "CELLS";

            std::string line;
            std::getline(f, line);
            auto split = TiGER::splitString(TiGER::trim(line));

            info.numOffsets = std::stoi(info.split[1]);
            info.numItems = std::stoi(info.split[2]);
            std::string dtype = vtkToTypeName.at(TiGER::toLower(split[1]));
            info.offsets = readIntData(f, dtype, info.isAscii, info.numOffsets);

            f.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            while (std::getline(f, line)) {
                if (line.size() > 2) {
                    break;
                }
            }
            split = TiGER::splitString(TiGER::trim(line));
            dtype = vtkToTypeName.at(TiGER::toLower(split[1]));
            info.connectivity = readIntData(f, dtype, info.isAscii, info.numItems);
        } else if (info.section == "POLYGONS" || info.section == "LINES") {
            info.active = "POLYGONS";

            std::string line;
            std::getline(f, line);
            auto split = TiGER::splitString(TiGER::trim(line));

            info.numOffsets = std::stoi(info.split[1]);
            info.numItems = std::stoi(info.split[2]);
            std::string dtype = vtkToTypeName.at(TiGER::toLower(split[1]));
            info.offsets = readIntData(f, dtype, info.isAscii, info.numOffsets);

            f.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            std::getline(f, line);
            split = TiGER::splitString(TiGER::trim(line));
            dtype = vtkToTypeName.at(TiGER::toLower(split[1]));
            info.connectivity = readIntData(f, dtype, info.isAscii, info.numItems);
        } else if (info.section == "CELL_TYPES") {
            info.active = "CELL_TYPES";
            info.numItems = std::stoi(info.split[1]);
            info.types = readCellTypes(f, info);
        } else if (info.section == "POINT_DATA") {
            info.active = "POINT_DATA";
            info.numItems = std::stoi(info.split[1]);
        } else if (info.section == "CELL_DATA") {
            info.active = "CELL_DATA";
            info.numItems = std::stoi(info.split[1]);
        } else if (info.section == "LOOKUP_TABLE") {
            info.numItems = std::stoi(info.split[2]);
            // 跳过 RGBA 数据
            if (info.isAscii) {
                double val;
                for (int i = 0; i < info.numItems * 4; ++i) {
                    f >> val;
                }
            } else {
                f.seekg(info.numItems * 4 * sizeof(float), std::ios::cur);
            }
        } else if (info.section == "COLOR_SCALARS") {
            int nValues = std::stoi(info.split[2]);
            // 跳过颜色数据
            if (info.isAscii) {
                double val;
                for (int i = 0; i < info.numItems * nValues; ++i) {
                    f >> val;
                }
            } else {
                f.seekg(info.numItems * nValues * sizeof(uint8_t), std::ios::cur);
            }
        }
    }

    void readSubsection(std::ifstream &f, VTKInfo &info)
    {
        VTKInfo::FieldData *d;
        if (info.active == "POINT_DATA") {
            d = &info.pointData;
        } else if (info.active == "CELL_DATA") {
            d = &info.cellDataRaw;
        } else if (info.active == "DATASET") {
            if (TiGER::vtkDatasetInfos.count(info.dataset["type"]) &&
                TiGER::vtkDatasetInfos.at(info.dataset["type"]).count(info.section)) {
                if (info.section.substr(1) == "_COORDINATES") {
                    info.numPoints = std::stoi(info.split[1]);
                    std::string dtype = toLower(info.split[2]);
                    info.dataset[info.section] = toString(readCoords(f, dtype, info));
                } else {
                    info.dataset[info.section] = toString(
                        std::vector<std::string>{info.split.begin() + 1, info.split.end()});
                    VTK_CHECK_OPERATION(info.split.size() - 1 != 3,
                                        FormatError,
                                        "Wrong number of info in section '" + info.section +
                                            "'. Need 3, got " +
                                            std::to_string(info.split.size() - 1) + ".");
                }
            }
            return;
        } else {
            d = &info.fieldData;
        }

        if (info.section == "SCALARS") {
            auto field = readScalarField(f, info);
            d->insert(field.begin(), field.end());
        } else if (info.section == "NORMALS") {
            auto field = readField(f, info, {3});
            d->insert(field.begin(), field.end());
        } else if (info.section == "VECTORS") {
            auto field = readField(f, info, {3});
            d->insert(field.begin(), field.end());
        } else if (info.section == "TENSORS") {
            auto field = readField(f, info, {3, 3});
            d->insert(field.begin(), field.end());
        } else if (info.section == "FIELD") {
            auto fields = readFields(f, info);
            d->insert(fields.begin(), fields.end());
        } else {
            VTK_CHECK_OPERATION(true, FormatError, "Unknown section '" + info.section + "'");
        }
    }

    void skipField(std::ifstream &f)
    {
        std::string line;
        while (true) {
            if (!std::getline(f, line)) {
                break;
            }
            line = trim(line);
            if (line.empty()) {
                break;
            }
        }
    }

    Eigen::VectorXd readPoints(std::ifstream &f, const std::string &dtype, const VTKInfo &info)
    {
        Eigen::VectorXd points(info.numPoints * 3);
        if (info.isAscii) {
            for (int i = 0; i < info.numPoints * 3; ++i) {
                f >> points(i);
            }
        } else {
            if (dtype == "float") {
                std::vector<float> temp(info.numPoints * 3);
                f.read(reinterpret_cast<char *>(temp.data()), info.numPoints * 3 * sizeof(float));
                for (int i = 0; i < info.numPoints * 3; ++i) {
                    points[i] = temp[i];
                }
            } else if (dtype == "double") {
                f.read(reinterpret_cast<char *>(points.data()),
                       info.numPoints * 3 * sizeof(double));
            } else {
                VTK_CHECK_OPERATION(true,
                                    FormatError,
                                    "Unsupported data type for points: " + dtype);
            }

            char c;
            VTK_CHECK_OPERATION(!f.get(c) || c != '\n',
                                FormatError,
                                "Expected newline after binary data");
        }
        return points;
    }

    Eigen::VectorXi readIntData(std::ifstream &f,
                                const std::string &dtype,
                                bool isAscii,
                                int numItems)
    {
        Eigen::VectorXi data(numItems);
        if (isAscii) {
            for (int i = 0; i < numItems; ++i) {
                f >> data(i);
            }
        } else {
            if (dtype == "int32" || dtype == "int") {
                f.read(reinterpret_cast<char *>(data.data()), numItems * sizeof(int32_t));
            } else if (dtype == "int64" || dtype == "long") {
                std::vector<int64_t> temp(data.size());
                f.read(reinterpret_cast<char *>(temp.data()), numItems * sizeof(int64_t));
                for (int i = 0; i < data.size(); ++i) {
                    if (temp[i] < std::numeric_limits<int>::min() ||
                        temp[i] > std::numeric_limits<int>::max()) {
                        VTK_CHECK_OPERATION(true, FormatError, "int64 value out of int32 range");
                    }
                    data(i) = static_cast<int>(temp[i]);
                }
            } else {
                VTK_CHECK_OPERATION(true, FormatError, "Unsupported binary dtype: " + dtype);
            }
            char c;
            VTK_CHECK_OPERATION(!f.get(c) || c != '\n',
                                FormatError,
                                "Expected newline after binary data");
        }

        return data;
    }

    Eigen::VectorXi readCellTypes(std::ifstream &f, const VTKInfo &info)
    {
        Eigen::VectorXi types(info.numItems);
        if (info.isAscii) {
            for (int i = 0; i < info.numItems; ++i) {
                f >> types(i);
            }
        } else {
            f.read(reinterpret_cast<char *>(types.data()), info.numItems * sizeof(int32_t));

            char c;
            VTK_CHECK_OPERATION(!f.get(c) || c != '\n',
                                FormatError,
                                "Expected newline after binary data");
        }

        return types;
    }

    std::vector<double> readCoords(std::ifstream &f, const std::string &dtype, const VTKInfo &info)
    {
        std::vector<double> coords(info.numPoints);
        if (info.isAscii) {
            for (int i = 0; i < info.numPoints; ++i) {
                f >> coords[i];
            }
        } else {
            if (dtype == "float") {
                std::vector<float> temp(info.numPoints);
                f.read(reinterpret_cast<char *>(temp.data()), info.numPoints * sizeof(float));
                for (int i = 0; i < info.numPoints; ++i) {
                    coords[i] = temp[i];
                }
            } else if (dtype == "double") {
                f.read(reinterpret_cast<char *>(coords.data()), info.numPoints * sizeof(double));
            } else {
                VTK_CHECK_OPERATION(true,
                                    FormatError,
                                    "Unsupported data type for coordinates: " + dtype);
            }

            char c;
            VTK_CHECK_OPERATION(!f.get(c) || c != '\n',
                                FormatError,
                                "Expected newline after binary data");
        }

        return coords;
    }

    VTKInfo::FieldData readScalarField(std::ifstream &f, const VTKInfo &info)
    {
        const std::string dataName = info.split[1];
        const std::string dtype = toLower(info.split[2]);
        int numComp = 1;
        if (info.split.size() > 3) {
            numComp = std::stoi(info.split[3]);
        }

        if (numComp < 1 || numComp > 4) {
            VTK_CHECK_OPERATION(true,
                                FormatError,
                                "The parameter numComp must range between (1,4) inclusive");
        }

        // Read LOOKUP_TABLE line
        std::string line;
        std::getline(f, line);
        auto tableSplit = splitString(trim(line));
        if (toUpper(tableSplit[0]) != "LOOKUP_TABLE") {
            VTK_CHECK_OPERATION(true, FormatError, "Expected LOOKUP_TABLE after SCALARS");
        }

        Eigen::VectorXd data(info.numItems * numComp);
        if (info.isAscii) {
            for (int i = 0; i < info.numItems * numComp; ++i) {
                f >> data(i);
            }
        } else {
            if (dtype == "float") {
                std::vector<float> temp(info.numItems * numComp);
                f.read(reinterpret_cast<char *>(temp.data()),
                       info.numItems * numComp * sizeof(float));
                for (int i = 0; i < info.numItems * numComp; ++i) {
                    data[i] = temp[i];
                }
            } else if (dtype == "double") {
                f.read(reinterpret_cast<char *>(data.data()),
                       info.numItems * numComp * sizeof(double));
            } else if (dtype == "char") {
                std::vector<char> temp(info.numItems * numComp);
                f.read(reinterpret_cast<char *>(temp.data()),
                       info.numItems * numComp * sizeof(char));
                for (int i = 0; i < info.numItems * numComp; ++i) {
                    data[i] = static_cast<double>(temp[i]);
                }
            } else if (dtype == "int") {
                std::vector<int> temp(info.numItems * numComp);
                f.read(reinterpret_cast<char *>(temp.data()),
                       info.numItems * numComp * sizeof(int));
                for (int i = 0; i < info.numItems * numComp; ++i) {
                    data[i] = static_cast<double>(temp[i]);
                }
            } else {
                VTK_CHECK_OPERATION(true,
                                    FormatError,
                                    "Unsupported data type for scalar field: " + dtype);
            }

            char c;
            VTK_CHECK_OPERATION(!f.get(c) || c != '\n',
                                FormatError,
                                "Expected newline after binary data");
        }

        return {
            {dataName + "_" + dtype, data}
        };
    }

    VTKInfo::FieldData readField(std::ifstream &f,
                                 const VTKInfo &info,
                                 const std::vector<size_t> &shape)
    {
        if (info.split.size() < 3) {
            VTK_CHECK_OPERATION(true, FormatError, "Insufficient field information");
        }

        const std::string &dataName = info.split[1];
        const std::string dtype = toLower(info.split[2]);
        size_t k = std::accumulate(shape.begin(), shape.end(), 1ULL, [](size_t x, size_t y) {
            return x * y;
        });
        Eigen::VectorXd data(info.numItems * k);

        if (info.isAscii) {
            for (size_t i = 0; i < info.numItems * k; ++i) {
                f >> data(i);
            }
        } else {
            if (dtype == "float") {
                std::vector<float> temp(info.numItems * k);
                f.read(reinterpret_cast<char *>(temp.data()), info.numItems * k * sizeof(float));
                for (int i = 0; i < info.numItems * k; ++i) {
                    data[i] = temp[i];
                }
            } else if (dtype == "double") {
                f.read(reinterpret_cast<char *>(data.data()), info.numItems * k * sizeof(double));
            } else {
                VTK_CHECK_OPERATION(true,
                                    FormatError,
                                    "Unsupported data type for scalar field: " + dtype);
            }

            char c;
            VTK_CHECK_OPERATION(!f.get(c) || c != '\n',
                                FormatError,
                                "Expected newline after binary data");
        }
        return {
            {dataName + "_" + dtype, data}
        };
    }

    VTKInfo::FieldData readFields(std::ifstream &f, const VTKInfo &info)
    {
        VTKInfo::FieldData data;
        int numFields = std::stoi(info.split[2]);
        while (numFields > 0) {
            std::string line;
            std::getline(f, line);
            line = TiGER::trim(line);
            if (line.empty()) {
                continue;
            }

            line = trim(line);
            auto split = splitString(line);
            if (split[0] == "METADATA") {
                while (std::getline(f, line) && line.find("END METADATA") == std::string::npos) {}
                std::getline(f, line);
            }

            std::istringstream iss(line);
            std::string name, dtype;
            int shape0, shape1;
            iss >> name >> shape0 >> shape1 >> dtype;
            dtype = toLower(dtype);
            if (!vtkToTypeName.count(dtype)) {
                VTK_CHECK_OPERATION(true, FormatError, "Unsupported data type: " + dtype);
            }

            Eigen::VectorXd dat(shape0 * shape1);
            if (info.isAscii) {
                for (int j = 0; j < shape0 * shape1; ++j) {
                    f >> dat(j);
                }
            } else {
                if (dtype == "float") {
                    std::vector<float> temp(shape0 * shape1);
                    f.read(reinterpret_cast<char *>(temp.data()), shape0 * shape1 * sizeof(float));
                    for (int i = 0; i < shape0 * shape1; ++i) {
                        dat[i] = temp[i];
                    }
                } else if (dtype == "double") {
                    f.read(reinterpret_cast<char *>(dat.data()), shape0 * shape1 * sizeof(double));
                } else if (dtype == "int") {
                    std::vector<int> temp(shape0 * shape1);
                    f.read(reinterpret_cast<char *>(temp.data()), shape0 * shape1 * sizeof(int));
                    for (int i = 0; i < shape0 * shape1; ++i) {
                        dat[i] = static_cast<double>(temp[i]);
                    }
                } else {
                    VTK_CHECK_OPERATION(true,
                                        FormatError,
                                        "Binary reading for type " + dtype + " not implemented");
                }

                char c;
                VTK_CHECK_OPERATION(!f.get(c) || c != '\n',
                                    FormatError,
                                    "Expected newline after binary data");
            }
            data[name + "_" + dtype] = std::move(dat);
            numFields -= 1;
        }
        return data;
    }
};

} // namespace TiGER
