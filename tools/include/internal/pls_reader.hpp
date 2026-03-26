#pragma once
#include "common/mesh_data_struct.h"
#include "internal/mesh_io_factory.hpp"
#include "internal/tools_utils.hpp"
#include "list_to_matrix.hpp"
#include "matrix_to_list.hpp"
#include "path_info.h"

#include <chrono>
#include <iomanip>
#include <sstream>

namespace TiGER {
class PLSReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(MshReader);
        readFacet(path, mesh);
        lastReadTime_ = TiGER_TIMER_END_SEC(MshReader);
    }
    void read(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER_TIMER_START(MshReader);
        TiGER_ERROR() << "Multi-mesh reading for PLS is not currently supported" << std::endl;
        lastReadTime_ = TiGER_TIMER_END_SEC(MshReader);
    }

    std::string about() { return "PLSReader"; }

private:
    bool readFacet(const std::string &fileName, Mesh &mesh)
    {
        // 1. ?????
        std::ifstream fin(fileName);
        if (!fin) {
            std::cerr << "Failed to open file: " << fileName << "\n";
            return false;
        }

        int nPoints = 0;
        int nFacets = 0;
        std::string line;

        // 2. ????????
        while (std::getline(fin, line)) {
            // ?????????
            if (line.empty() || line[0] == '#') {
                continue;
            }

            // 2.1 ?????????????
            if (line.find("Grid") != std::string::npos) {
                // ????????????
                std::getline(fin, line);

                // ???????????
                std::getline(fin, line);
                nPoints = std::stoi(line);

                // ????????��???

                mesh.points.resize(nPoints, 3);
                // mesh.V.resize(nPoints, 3);

                // ???????????
                for (int i = 0; i < nPoints; ++i) {
                    if (!std::getline(fin, line)) {
                        std::cerr << "Unexpected end of file while reading vertices" << "\n";
                        return false;
                    }

                    auto words = TiGER::splitString(line);
                    if (words.size() < 3) {
                        std::cerr << "Invalid vertex data at line " << i + 1 << "\n";
                        continue;
                    }

                    for (int j = 0; j < 3; ++j) {
                        mesh.points(i, j) = std::stod(words[j]);
                    }
                }
            }

            // 2.2 ????????????
            if (line.find("Triangles") != std::string::npos) {
                // ???????????????
                std::getline(fin, line);
                auto words = TiGER::splitString(line);
                nFacets = std::stoi(words[0]);

                CellBlock cb;
                Eigen::MatrixXi facetMark(nFacets, 1);
                std::vector<std::vector<int>> cellData;
                cellData.resize(nFacets);

                // mesh.T.resize(nFacets, 3);
                // mesh.M.resize(nFacets, 1);

                // ??????????
                for (int i = 0; i < nFacets; ++i) {
                    if (!std::getline(fin, line)) {
                        std::cerr << "Unexpected end of file while reading faces" << "\n";
                        return false;
                    }

                    words = TiGER::splitString(line);
                    if (words.size() < 5) {
                        std::cerr << "Invalid face data at face " << i + 1 << "\n";
                        continue;
                    }

                    // ?��????????????0-based??
                    for (int j = 0; j < 3; ++j) {
                        cellData[i].resize(3);
                        cellData[i][j] = std::stoi(words[j]) - 1;
                        // mesh.T(i, j) = std::stoi(words[j]) - 1;
                    }

                    // ?��??????
                    facetMark(i, 0) = std::stoi(words[4]);
                    // mesh.M(i, 0) = std::stoi(words[4]);
                }
                cb.type = "triangle";
                cb.data = cellData;
                cb.dim = topologicalDimension.find("triangle")->second;
                mesh.cells.push_back(cb);
                mesh.cellMi["facet_mark"] = facetMark;
            }
        }
        return true;
    }
};

} // namespace TiGER
