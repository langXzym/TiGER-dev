#pragma once
#include "mesh_reader.h"

#include "common/exception.hpp"
#include "tools_utils.hpp"

#define OBJ_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

class OBJReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(OBJReader);
        mesh = readBuffer(path);
        lastReadTime_ = TiGER_TIMER_END_SEC(OBJReader);
    }

    void read(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER_TIMER_START(OBJReader);
        TiGER_ERROR() << "Multi-mesh reading for .obj is not currently supported" << std::endl;
        lastReadTime_ = TiGER_TIMER_END_SEC(OBJReader);
    }

    std::string about() { return "OBJReader"; }

private:
    TiGER::Mesh readBuffer(const std::string &path)
    {
        std::ifstream f(path);
        OBJ_CHECK_OPERATION(!f.is_open(), Error, path);

        std::vector<std::vector<double>> points;
        std::vector<std::vector<double>> vertexNormals;
        std::vector<std::vector<double>> textureCoords;
        std::vector<std::vector<std::vector<int>>> faceGroups;
        std::vector<std::vector<int>> faceGroupIds;
        int faceGroupId = -1;

        std::string line;

        while (std::getline(f, line)) {
            // Remove leading/trailing whitespace
            size_t start = line.find_first_not_of(" \t\r\n");
            if (start == std::string::npos) {
                // Empty line
                continue;
            }
            size_t end = line.find_last_not_of(" \t\r\n");
            std::string strip = line.substr(start, end - start + 1);

            // Skip comments and empty lines
            if (strip.empty() || strip[0] == '#') {
                continue;
            }

            // Split the line
            std::vector<std::string> split;
            std::istringstream iss(strip);
            std::string item;
            while (iss >> item) {
                split.push_back(item);
            }

            if (split.empty()) {
                continue;
            }

            if (split[0] == "v") {
                std::vector<double> point;
                for (size_t i = 1; i < split.size(); i++) {
                    point.push_back(std::stod(split[i]));
                }
                points.push_back(point);
            } else if (split[0] == "vn") {
                std::vector<double> normal;
                for (size_t i = 1; i < split.size(); i++) {
                    normal.push_back(std::stod(split[i]));
                }
                vertexNormals.push_back(normal);
            } else if (split[0] == "vt") {
                std::vector<double> texCoord;
                for (size_t i = 1; i < split.size(); i++) {
                    texCoord.push_back(std::stod(split[i]));
                }
                textureCoords.push_back(texCoord);
            } else if (split[0] == "s") {
                // "s 1" or "s off" controls smooth shading - ignore
            } else if (split[0] == "f") {
                std::vector<int> face;
                for (size_t i = 1; i < split.size(); i++) {
                    // Split by '/' and take the first element (vertex index)
                    std::string vertexStr = split[i];
                    size_t slashPos = vertexStr.find('/');
                    if (slashPos != std::string::npos) {
                        vertexStr = vertexStr.substr(0, slashPos);
                    }
                    if (!vertexStr.empty()) {
                        face.push_back(std::stoi(vertexStr));
                    }
                }

                if (faceGroups.empty() || (!faceGroups.back().empty() &&
                                            faceGroups.back().back().size() != face.size())) {
                    faceGroups.push_back(std::vector<std::vector<int>>());
                    faceGroupIds.push_back(std::vector<int>());
                }

                faceGroups.back().push_back(face);
                faceGroupIds.back().push_back(faceGroupId);
            } else if (split[0] == "g") {
                // New group
                faceGroups.push_back(std::vector<std::vector<int>>());
                faceGroupIds.push_back(std::vector<int>());
                faceGroupId++;
            } else {
                // Ignore other elements
            }
        }

        // Remove empty groups
        auto removeEmpty = [](const std::vector<std::vector<std::vector<int>>> &groups) {
            std::vector<std::vector<std::vector<int>>> result;
            for (const auto &group : groups) {
                if (!group.empty()) {
                    result.push_back(group);
                }
            }
            return result;
        };

        faceGroups = removeEmpty(faceGroups);

        auto removeEmptyIds = [](const std::vector<std::vector<int>> &ids) {
            std::vector<std::vector<int>> result;
            for (const auto &groupIds : ids) {
                if (!groupIds.empty()) {
                    result.push_back(groupIds);
                }
            }
            return result;
        };

        faceGroupIds = removeEmptyIds(faceGroupIds);

        // Convert points to Eigen matrix
        Eigen::MatrixX3d pointsMatrix;
        if (!points.empty()) {
            pointsMatrix.resize(points.size(), 3);
            for (size_t i = 0; i < points.size(); i++) {
                for (size_t j = 0; j < std::min(points[i].size(), size_t(3)); j++) {
                    pointsMatrix(i, j) = points[i][j];
                }
                // Fill remaining columns with zeros if needed
                for (size_t j = points[i].size(); j < 3; j++) {
                    pointsMatrix(i, j) = 0.0;
                }
            }
        } else {
            pointsMatrix.resize(0, 3);
        }

        // Convert texture coordinates to Eigen matrix
        Eigen::MatrixXd textureCoordsMatrix;
        if (!textureCoords.empty()) {
            size_t maxCols = 0;
            for (const auto &tc : textureCoords) {
                maxCols = std::max(maxCols, tc.size());
            }
            textureCoordsMatrix.resize(textureCoords.size(), maxCols);
            for (size_t i = 0; i < textureCoords.size(); i++) {
                for (size_t j = 0; j < textureCoords[i].size(); j++) {
                    textureCoordsMatrix(i, j) = textureCoords[i][j];
                }
                // Fill remaining columns with zeros if needed
                for (size_t j = textureCoords[i].size(); j < maxCols; j++) {
                    textureCoordsMatrix(i, j) = 0.0;
                }
            }
        } else {
            textureCoordsMatrix.resize(0, 0);
        }

        // Convert vertex normals to Eigen matrix
        Eigen::MatrixXd vertexNormalsMatrix;
        if (!vertexNormals.empty()) {
            size_t maxCols = 0;
            for (const auto &vn : vertexNormals) {
                maxCols = std::max(maxCols, vn.size());
            }
            vertexNormalsMatrix.resize(vertexNormals.size(), maxCols);
            for (size_t i = 0; i < vertexNormals.size(); i++) {
                for (size_t j = 0; j < vertexNormals[i].size(); j++) {
                    vertexNormalsMatrix(i, j) = vertexNormals[i][j];
                }
                // Fill remaining columns with zeros if needed
                for (size_t j = vertexNormals[i].size(); j < maxCols; j++) {
                    vertexNormalsMatrix(i, j) = 0.0;
                }
            }
        } else {
            vertexNormalsMatrix.resize(0, 0);
        }

        // Create point data
        std::unordered_map<std::string, Eigen::MatrixXd> pointData;
        if (textureCoordsMatrix.rows() > 0) {
            pointData["obj:vt"] = textureCoordsMatrix;
        }
        if (vertexNormalsMatrix.rows() > 0) {
            pointData["obj:vn"] = vertexNormalsMatrix;
        }

        // Convert face groups to cell blocks
        std::vector<CellBlock> cells;
        std::vector<std::vector<int>> cellGroupIds;

        for (size_t i = 0; i < faceGroups.size(); i++) {
            const auto &faceGroup = faceGroups[i];
            const auto &groupIds = faceGroupIds[i];

            if (faceGroup.empty()) {
                continue;
            }

            // Determine cell type based on number of vertices per face
            size_t vertexCount = faceGroup[0].size();
            std::string cellType;

            if (vertexCount == 3) {
                cellType = "triangle";
            } else if (vertexCount == 4) {
                cellType = "quad";
            } else {
                cellType = "polygon";
            }

            // Convert faces to cell data (subtract 1 for 0-based indexing)
            std::vector<std::vector<int>> cellData;
            for (const auto &face : faceGroup) {
                std::vector<int> cell;
                for (int vertexIndex : face) {
                    cell.push_back(vertexIndex - 1);
                }
                cellData.push_back(cell);
            }

            cells.emplace_back(cellType, cellData);
            cellGroupIds.push_back(groupIds);
        }

        // Create mesh
        Mesh mesh;
        mesh.points = pointsMatrix;
        mesh.cells = cells;
        mesh.pntMd = pointData;

        // Convert cell group ids to Eigen matrix and store in cell data
        if (!cellGroupIds.empty()) {
            Eigen::MatrixXi groupIdsMatrix;
            size_t maxCols = 0;
            for (const auto &group : cellGroupIds) {
                maxCols = std::max(maxCols, group.size());
            }
            groupIdsMatrix.resize(cellGroupIds.size(), maxCols);
            for (size_t i = 0; i < cellGroupIds.size(); i++) {
                for (size_t j = 0; j < cellGroupIds[i].size(); j++) {
                    groupIdsMatrix(i, j) = cellGroupIds[i][j];
                }
                // Fill remaining columns with -1 if needed
                for (size_t j = cellGroupIds[i].size(); j < maxCols; j++) {
                    groupIdsMatrix(i, j) = -1;
                }
            }
            mesh.cellMi["obj:group_ids"] = groupIdsMatrix;
        }

        return mesh;
    }
};
} // namespace TiGER
