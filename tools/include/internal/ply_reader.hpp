#pragma once

#include "mesh_reader.h"

#include "common/exception.hpp"
#include "tools_utils.hpp"

#include <regex>

#define PLY_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

class PLYReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(PLYReader);
        std::ifstream f(path, std::ios::binary);
        PLY_CHECK_OPERATION(!f.is_open(), Error, path);

        mesh = readBuffer(f);
        lastReadTime_ = TiGER_TIMER_END_SEC(PLYReader);
    }

    void read(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER_TIMER_START(PLYReader);
        TiGER_ERROR() << "Multi-mesh reading for .ply is not currently supported" << std::endl;
        lastReadTime_ = TiGER_TIMER_END_SEC(PLYReader);
    }

    std::string about() { return "PLYReader"; }

private:
    Mesh readBuffer(std::istream &f)
    {
        // Check PLY header
        std::string line;
        std::getline(f, line);
        if (line != "ply") {
            throw std::runtime_error("Not a PLY file");
        }

        // Read format
        bool isBinary = false;
        bool isLittleEndian = true;
        line = nextLine(f);
        if (line == "format ascii 1.0") {
            isBinary = false;
        } else if (line == "format binary_little_endian 1.0") {
            isBinary = true;
            isLittleEndian = true;
        } else if (line == "format binary_big_endian 1.0") {
            isBinary = true;
            isLittleEndian = false;
        } else {
            throw std::runtime_error("Unsupported PLY format");
        }

        // Parse header
        size_t numVerts = 0;
        size_t numCells = 0;
        std::vector<std::string> pointDataNames;
        std::vector<std::string> pointDataFormats;
        std::vector<std::string> cellDataNames;
        std::vector<std::pair<std::string, std::string>> cellDataDtypes;

        line = nextLine(f);
        while (line != "end_header") {
            if (line.substr(0, 8) == "comment") {
                line = nextLine(f);
                continue;
            }

            std::smatch match;
            if (std::regex_match(line, match, std::regex("element vertex (\\d+)"))) {
                numVerts = std::stoul(match[1].str());

                // Read point properties
                line = nextLine(f);
                while (line.substr(0, 8) == "property") {
                    std::regex_match(line, match, std::regex("property (.+) (.+)"));
                    pointDataFormats.emplace_back(match[1].str());
                    pointDataNames.emplace_back(match[2].str());
                    line = nextLine(f);
                }
            } else if (std::regex_match(line, match, std::regex("element face (\\d+)"))) {
                numCells = std::stoul(match[1].str());

                // Read cell properties
                line = nextLine(f);
                while (line.substr(0, 8) == "property") {
                    if (line.substr(0, 13) == "property list") {
                        std::regex_match(line, match, std::regex("property list (.+) (.+) (.+)"));
                        cellDataDtypes.emplace_back(match[1].str(), match[2].str());
                        cellDataNames.emplace_back(match[3].str());
                    } else {
                        std::regex_match(line, match, std::regex("property (.+) (.+)"));
                        cellDataDtypes.emplace_back("", match[1].str());
                        cellDataNames.emplace_back(match[2].str());
                    }
                    line = nextLine(f);
                }
            } else {
                throw std::runtime_error("Unexpected line in header: " + line);
            }
        }

        if (isBinary) {
            return readBinary(f,
                              isLittleEndian,
                              pointDataNames,
                              pointDataFormats,
                              numVerts,
                              numCells,
                              cellDataNames,
                              cellDataDtypes);
        } else {
            return readAscii(f,
                             pointDataNames,
                             pointDataFormats,
                             numVerts,
                             numCells,
                             cellDataNames,
                             cellDataDtypes);
        }
    }

    std::string nextLine(std::istream &f)
    {
        std::string line;
        while (std::getline(f, line)) {
            line = trim(line);
            if (!line.empty() && line.substr(0, 7) != "comment") {
                return line;
            }
        }
        return "";
    }

    Mesh readAscii(std::istream &f,
                   const std::vector<std::string> &pointDataNames,
                   const std::vector<std::string> &pointDataFormats,
                   size_t numVerts,
                   size_t numCells,
                   const std::vector<std::string> &cellDataNames,
                   const std::vector<std::pair<std::string, std::string>> &cellDataDtypes)
    {
        // Read vertex data
        Eigen::MatrixX3d vertices(numVerts, 3);
        std::unordered_map<std::string, Eigen::MatrixXd> pntMd;
        std::unordered_map<std::string, Eigen::MatrixXi> pntMi;
        for (size_t i = 0; i < numVerts; ++i) {
            std::string line;
            std::getline(f, line);
            std::istringstream iss(line);

            // Read coordinates and store directly in Eigen matrix
            iss >> vertices(i, 0) >> vertices(i, 1) >> vertices(i, 2);

            // Read additional point data
            for (size_t j = 3; j < pointDataNames.size(); ++j) {
                const std::string &name = pointDataNames[j];
                if (i == 0) {
                    if (pointDataFormats[i] == "double" || pointDataFormats[i] == "float") {
                        pntMd[name] = Eigen::MatrixXd(numVerts, 1);
                    } else {
                        pntMi[name] = Eigen::MatrixXi(numVerts, 1);
                    }
                }
                if (pointDataFormats[i] == "double" || pointDataFormats[i] == "float") {
                    iss >> pntMd[name](i, 0);
                } else {
                    iss >> pntMi[name](i, 0);
                }
            }
        }

        // Read cell data
        std::vector<CellBlock> cellBlocks;
        std::unordered_map<std::string, Eigen::MatrixXd> cellMd;
        std::unordered_map<std::string, Eigen::MatrixXi> cellMi;
        for (size_t k = 0; k < numCells; ++k) {
            std::string line;
            std::getline(f, line);
            std::istringstream iss(line);

            if (k == 0) {
                // Initialize cell data structures
                for (size_t i = 0; i < cellDataNames.size(); ++i) {
                    const std::string &name = cellDataNames[i];
                    if (name != "vertex_indices") {
                        // Assume all cell data is double for now
                        // You may need additional logic to determine if it should be MatrixXi
                        cellMd[name] = Eigen::MatrixXd(numCells, 1);
                    }
                }
            }

            size_t count;
            iss >> count;
            std::vector<int> indices(count);
            for (size_t i = 0; i < count; ++i) {
                iss >> indices[i];
            }

            // Add to appropriate cell block
            std::string cellType = cellTypeFromCount(count);
            bool found = false;
            for (auto &block : cellBlocks) {
                if (block.type == cellType && block.data[0].size() == count) {
                    block.data.push_back(indices);
                    found = true;
                    break;
                }
            }
            if (!found) {
                cellBlocks.push_back({cellType, {indices}});
            }

            // Read additional cell data
            for (size_t i = 0; i < cellDataNames.size(); ++i) {
                const std::string &name = cellDataNames[i];
                if (name != "vertex_indices") {
                    if (i == 0) {
                        if (cellDataDtypes[i].second == "double" ||
                            cellDataDtypes[i].second == "float") {
                            cellMd[name] = Eigen::MatrixXd(numVerts, 1);
                        } else {
                            cellMi[name] = Eigen::MatrixXi(numVerts, 1);
                        }
                    }
                    if (cellDataDtypes[i].second == "double" ||
                        cellDataDtypes[i].second == "float") {
                        iss >> cellMd[name](i, 0);
                    } else {
                        iss >> cellMi[name](i, 0);
                    }
                }
            }
        }

        TiGER::Mesh mesh;
        mesh.points = std::move(vertices);
        mesh.cells = std::move(cellBlocks);
        mesh.pntMd = std::move(pntMd);
        mesh.pntMi = std::move(pntMi);
        mesh.cellMd = std::move(cellMd);
        mesh.cellMi = std::move(cellMi);

        return mesh;
    }

    Mesh readBinary(std::istream &f,
                    bool isLittleEndian,
                    const std::vector<std::string> &pointDataNames,
                    const std::vector<std::string> &pointDataFormats,
                    size_t numVerts,
                    size_t numCells,
                    const std::vector<std::string> &cellDataNames,
                    const std::vector<std::pair<std::string, std::string>> &cellDataDtypes)
    {
        // Read vertex data
        Eigen::MatrixX3d vertices(numVerts, 3);
        std::unordered_map<std::string, Eigen::MatrixXd> pntMd;
        std::unordered_map<std::string, Eigen::MatrixXi> pntMi;
        for (size_t i = 0; i < numVerts; ++i) {
            // Read coordinates
            vertices(i, 0) = readBinaryValue<double>(f, isLittleEndian);
            vertices(i, 1) = readBinaryValue<double>(f, isLittleEndian);
            vertices(i, 2) = readBinaryValue<double>(f, isLittleEndian);

            // Read additional point data
            for (size_t j = 3; j < pointDataNames.size(); ++j) {
                const std::string &name = pointDataNames[j];
                if (i == 0) {
                    if (pointDataFormats[i] == "double" || pointDataFormats[i] == "float") {
                        pntMd[name] = Eigen::MatrixXd(numVerts, 1);
                    } else {
                        pntMi[name] = Eigen::MatrixXi(numVerts, 1);
                    }
                }

                // 当前类型处理过于简单，后续应作出修改
                if (pointDataFormats[i] == "double") {
                    pntMd[name](i, 0) = readBinaryValue<double>(f, isLittleEndian);
                } else if (pointDataFormats[i] == "float") {
                    pntMd[name](i, 0) = readBinaryValue<float>(f, isLittleEndian);
                } else {
                    pntMi[name](i, 0) = readBinaryValue<int>(f, isLittleEndian);
                }
            }
        }

        // Read cell data
        std::vector<CellBlock> cellBlocks;
        std::unordered_map<std::string, Eigen::MatrixXd> cellMd;
        std::unordered_map<std::string, Eigen::MatrixXi> cellMi;
        for (size_t k = 0; k < numCells; ++k) {
            // Read vertex indices
            uint8_t count = readBinaryValue<uint8_t>(f, isLittleEndian);
            std::vector<int> indices(count);
            for (size_t i = 0; i < count; ++i) {
                indices[i] = readBinaryValue<int>(f, isLittleEndian);
            }

            // Add to appropriate cell block
            std::string cellType = cellTypeFromCount(count);
            bool found = false;
            for (auto &block : cellBlocks) {
                if (block.type == cellType && block.data[0].size() == count) {
                    block.data.emplace_back(indices);
                    found = true;
                    break;
                }
            }
            if (!found) {
                cellBlocks.push_back({cellType, {indices}});
            }

            // Read additional cell data
            for (size_t i = 0; i < cellDataNames.size(); ++i) {
                const std::string &name = cellDataNames[i];
                if (name != "vertex_indices") {
                    if (i == 0) {
                        if (cellDataDtypes[i].second == "double" ||
                            cellDataDtypes[i].second == "float") {
                            cellMd[name] = Eigen::MatrixXd(numVerts, 1);
                        } else {
                            cellMi[name] = Eigen::MatrixXi(numVerts, 1);
                        }
                    }
                    if (pointDataFormats[i] == "double") {
                        cellMd[name](i, 0) = readBinaryValue<double>(f, isLittleEndian);
                    } else if (pointDataFormats[i] == "float") {
                        cellMd[name](i, 0) = readBinaryValue<float>(f, isLittleEndian);
                    } else {
                        cellMi[name](i, 0) = readBinaryValue<int>(f, isLittleEndian);
                    }
                }
            }
        }

        TiGER::Mesh mesh;
        mesh.points = std::move(vertices);
        mesh.cells = std::move(cellBlocks);
        mesh.pntMd = std::move(pntMd);
        mesh.pntMi = std::move(pntMi);
        mesh.cellMd = std::move(cellMd);
        mesh.cellMi = std::move(cellMi);

        return mesh;
    }

    template <typename T>
    T readBinaryValue(std::istream &f, bool isLittleEndian)
    {
        union {
            T value;
            char bytes[sizeof(T)];
        } data;

        f.read(data.bytes, sizeof(T));
        if (!isLittleEndian) {
            std::reverse(data.bytes, data.bytes + sizeof(T));
        }
        return data.value;
    }

    std::string cellTypeFromCount(size_t count)
    {
        switch (count) {
            case 1:
                return "vertex";
            case 2:
                return "line";
            case 3:
                return "triangle";
            case 4:
                return "quad";
            default:
                return "polygon";
        }
    }
};

} // namespace TiGER
