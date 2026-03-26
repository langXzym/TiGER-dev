#pragma once

#include "mesh_io.h"

// ------------------------------usage example--------------------------------
//TiGER::SurfaceMesh surfMesh;
//TiGER::VolumeMesh volMesh;
//TiGER::readMesh(path, surfMesh, volMesh);
//
//TiGER::CFX5Writer cfx5Writer;
//bool a = cfx5Writer.writeCFX5(path, surfMesh, volMesh);

namespace TiGER {

struct cfxPoint3D {
    double x, y, z;
    cfxPoint3D()
        : x(0)
        , y(0)
        , z(0)
    {}
    cfxPoint3D(double x_, double y_, double z_)
        : x(static_cast<double>(x_))
        , y(static_cast<double>(y_))
        , z(static_cast<double>(z_))
    {}
};

struct Cell {
    std::vector<int> vertexIndices;
    int cellType; 
    int originalIndex;

    Cell()
        : cellType(0)
        , originalIndex(-1)
    {}
    Cell(const std::vector<int> &indices, int type, int origIdx)
        : vertexIndices(indices)
        , cellType(type)
        , originalIndex(origIdx)
    {}
};

class CFX5Writer{
private:
    std::vector<cfxPoint3D> globalVertices;
    std::vector<Cell> globalCells;
    std::vector<int> blockCellCounts;
    std::vector<int> blockVertexOffsets;
    int blockPartitionCount;
    std::vector<int> originalToSortedIndex;
    std::vector<std::vector<int>> cellVertexLists;
    std::map<int, int> sortedCellIdToGlobalIdx;
    std::map<std::string, std::vector<std::pair<int, int>>> boundaryFaces;

    struct CellFace {
        size_t faceHash;
        int cellIdx;
        int localFaceIdx;
        std::vector<int> faceVertices;

        bool operator==(const CellFace &other) const
        {
            if (faceHash != other.faceHash) {
                return false;
            }
            return faceVertices == other.faceVertices;
        }
    };

    static int getCellTypePriority(int cellType)
    {
        if (cellType == 10) {
            return 0; 
        }
        if (cellType == 13) {
            return 1; 
        }
        if (cellType == 12) {
            return 2; 
        }
        if (cellType == 14) {
            return 3; 
        }
        return 4;
    }

    cfxPoint3D calculateFaceNormal(const cfxPoint3D &p1, const cfxPoint3D &p2, const cfxPoint3D &p3)
    {
        double vx1 = p2.x - p1.x;
        double vy1 = p2.y - p1.y;
        double vz1 = p2.z - p1.z;
        double vx2 = p3.x - p1.x;
        double vy2 = p3.y - p1.y;
        double vz2 = p3.z - p1.z;

        cfxPoint3D normal;
        normal.x = vy1 * vz2 - vz1 * vy2;
        normal.y = vz1 * vx2 - vx1 * vz2;
        normal.z = vx1 * vy2 - vy1 * vx2;

        double len = sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
        if (len > 1e-8) {
            normal.x /= len;
            normal.y /= len;
            normal.z /= len;
        }
        return normal;
    }

    cfxPoint3D calculateTetraCenter(const std::vector<cfxPoint3D> &vertices)
    {
        cfxPoint3D center;
        center.x = (vertices[0].x + vertices[1].x + vertices[2].x + vertices[3].x) / 4.0f;
        center.y = (vertices[0].y + vertices[1].y + vertices[2].y + vertices[3].y) / 4.0f;
        center.z = (vertices[0].z + vertices[1].z + vertices[2].z + vertices[3].z) / 4.0f;
        return center;
    }

    cfxPoint3D calculateTriFaceCenter(const cfxPoint3D &p1, const cfxPoint3D &p2, const cfxPoint3D &p3)
    {
        cfxPoint3D center;
        center.x = (p1.x + p2.x + p3.x) / 3.0f;
        center.y = (p1.y + p2.y + p3.y) / 3.0f;
        center.z = (p1.z + p2.z + p3.z) / 3.0f;
        return center;
    }

    bool isFaceNormalOutward(const cfxPoint3D &faceNormal,
                             const cfxPoint3D &faceCenter,
                             const cfxPoint3D &tetraCenter)
    {
        double dx = tetraCenter.x - faceCenter.x;
        double dy = tetraCenter.y - faceCenter.y;
        double dz = tetraCenter.z - faceCenter.z;
        double dot = faceNormal.x * dx + faceNormal.y * dy + faceNormal.z * dz;
        return dot < -1e-8;
    }

    void extractCellFaces(const Cell &cell, int cellGlobalIdx, std::vector<CellFace> &outputFaces)
    {
        outputFaces.clear();
        const auto &vertices = cell.vertexIndices;

        std::vector<std::vector<int>> faceVertexIndices;
        switch (cell.cellType) {
            case 10:
            { 
                std::vector<cfxPoint3D> tetraVerts(4);
                for (int i = 0; i < 4; ++i) {
                    int vtxIdx = cell.vertexIndices[i];
                    if (vtxIdx < 0 || vtxIdx >= (int)globalVertices.size()) {
                        return;
                    }
                    tetraVerts[i] = globalVertices[vtxIdx];
                }

                cfxPoint3D tetraCenter = calculateTetraCenter(tetraVerts);

                std::map<int, std::vector<int>> defaultFaces;
                defaultFaces[3] = {0, 1, 2}; 
                defaultFaces[2] = {0, 1, 3}; 
                defaultFaces[1] = {0, 2, 3}; 
                defaultFaces[0] = {1, 2, 3}; 

                std::map<int, bool> faceOutward;
                for (const auto &pair : defaultFaces) {
                    int excludeVtx = pair.first;
                    const std::vector<int> &faceVtxIdxs = pair.second;
                    const cfxPoint3D &p1 = tetraVerts[faceVtxIdxs[0]];
                    const cfxPoint3D &p2 = tetraVerts[faceVtxIdxs[1]];
                    const cfxPoint3D &p3 = tetraVerts[faceVtxIdxs[2]];
                    cfxPoint3D normal = calculateFaceNormal(p1, p2, p3);
                    cfxPoint3D faceCenter = calculateTriFaceCenter(p1, p2, p3);
                    faceOutward[excludeVtx] = isFaceNormalOutward(normal, faceCenter, tetraCenter);
                }

                std::vector<std::vector<int>> finalFaceVtxIdxs(4);
                bool face3Outward = faceOutward[1];
                bool face4Outward = faceOutward[0];
                if (!face3Outward || !face4Outward) {
                    finalFaceVtxIdxs[0] = defaultFaces[3];
                    finalFaceVtxIdxs[1] = defaultFaces[2];
                    finalFaceVtxIdxs[2] = defaultFaces[0];
                    finalFaceVtxIdxs[3] = defaultFaces[1];
                } else {
                    finalFaceVtxIdxs[0] = defaultFaces[3];
                    finalFaceVtxIdxs[1] = defaultFaces[2];
                    finalFaceVtxIdxs[2] = defaultFaces[1];
                    finalFaceVtxIdxs[3] = defaultFaces[0];
                }

                for (int i = 0; i < 4; ++i) {
                    std::vector<int> faceVtxIdxs = finalFaceVtxIdxs[i];
                    const cfxPoint3D &p1 = tetraVerts[faceVtxIdxs[0]];
                    const cfxPoint3D &p2 = tetraVerts[faceVtxIdxs[1]];
                    const cfxPoint3D &p3 = tetraVerts[faceVtxIdxs[2]];
                    cfxPoint3D normal = calculateFaceNormal(p1, p2, p3);
                    cfxPoint3D faceCenter = calculateTriFaceCenter(p1, p2, p3);
                    bool outward = isFaceNormalOutward(normal, faceCenter, tetraCenter);
                    if (!outward) {
                        std::swap(faceVtxIdxs[1], faceVtxIdxs[2]); // 反转顺序
                    }
                    finalFaceVtxIdxs[i] = faceVtxIdxs;
                }

                faceVertexIndices = finalFaceVtxIdxs;
                break;
            }
            case 14: 
                faceVertexIndices = {
                    {0, 1, 2, 3},
                    {0, 1, 4},
                    {1, 2, 4},
                    {2, 3, 4},
                    {3, 0, 4}
                };
                break;
            case 13: 
                faceVertexIndices = {
                    
                    {2, 0, 3, 5},
                    {0, 1, 4, 3},
                    {1, 2, 5, 4},
                    {0, 1, 2},
                    {3, 4, 5}
                };
                break;
            case 12: 
                faceVertexIndices = {
                    {0, 1, 2, 3},
                    {4, 5, 6, 7},
                    {0, 1, 5, 4},
                    {1, 2, 6, 5},
                    {2, 3, 7, 6},
                    {3, 0, 4, 7}
                };
                break;
            default:
                return;
        }

        for (size_t i = 0; i < faceVertexIndices.size(); ++i) {
            CellFace face;
            face.cellIdx = cellGlobalIdx;
            face.localFaceIdx = static_cast<int>(i) + 1;

            std::vector<int> tempVertices;
            for (int vi : faceVertexIndices[i]) {
                int globalVtx = vertices[vi];
                tempVertices.push_back(globalVtx);
            }
            std::sort(tempVertices.begin(), tempVertices.end());
            size_t seed = tempVertices.size();
            for (int v : tempVertices) {
                seed ^= std::hash<int>()(v) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            }
            face.faceHash = seed;
            face.faceVertices.swap(tempVertices);

            outputFaces.push_back(face);
        }
    }

    void TiGER::CFX5Writer::findBoundaryFaces(const SurfaceMesh &surfMesh)
        {
        boundaryFaces.clear();
        std::vector<CellFace> tempCellFaces;

        std::vector<std::pair<int, std::string>> bcKeyNamePairs;
        for (const auto &bcPair : surfMesh.bc.entity_to_boundary) {
            int bcKey = bcPair.first;
            std::string bcName = bcPair.second.second;
            bcKeyNamePairs.emplace_back(bcKey, bcName);
        }
        std::sort(bcKeyNamePairs.begin(), bcKeyNamePairs.end(), [](const auto &a, const auto &b) {
            return a.first < b.first;
        });

        std::vector<std::string> bcNameList;
        std::unordered_set<std::string> bcNameSet;
        for (const auto &pair : bcKeyNamePairs) {
            const std::string &bcName = pair.second;
            std::string processedBCName = removeBC1OnPrefix(bcName);
            if (bcNameSet.find(processedBCName) == bcNameSet.end()) {
                bcNameSet.insert(processedBCName);
                bcNameList.push_back(processedBCName);
            }
        }
        if (bcNameList.empty()) {
            bcNameList.push_back("wall");
        }
        size_t totalBoundaryFaces = surfMesh.tris.size() + surfMesh.quads.size();
        std::vector<int> tempBCIndices = surfMesh.attribute_cell_int;
        if (tempBCIndices.size() < totalBoundaryFaces) {
            tempBCIndices.reserve(totalBoundaryFaces);
            for (size_t i = tempBCIndices.size(); i < totalBoundaryFaces; ++i) {
                tempBCIndices.push_back(0);
            }
        } else if (tempBCIndices.size() > totalBoundaryFaces) {
            tempBCIndices.resize(totalBoundaryFaces);
        }

        std::unordered_map<size_t, std::pair<int, int>> faceHashToCellInfo;
        for (int cellIdx = 0; cellIdx < (int)globalCells.size(); ++cellIdx) {
            const auto &cell = globalCells[cellIdx];
            if (cell.vertexIndices.empty()) {
                continue;
            }
            extractCellFaces(cell, cellIdx, tempCellFaces);
            for (const auto &face : tempCellFaces) {
                faceHashToCellInfo[face.faceHash] = {cellIdx, face.localFaceIdx};
            }
            tempCellFaces.clear();
        }

        for (size_t faceIdx = 0; faceIdx < surfMesh.tris.size(); ++faceIdx) {
            const auto &tri = surfMesh.tris[faceIdx];
            std::vector<int> faceVerts = {tri[0], tri[1], tri[2]};
            std::sort(faceVerts.begin(), faceVerts.end());

            size_t seed = faceVerts.size();
            for (int v : faceVerts) {
                seed ^= std::hash<int>()(v) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            }

            auto hashIt = faceHashToCellInfo.find(seed);
            if (hashIt == faceHashToCellInfo.end()) {
                continue;
            }

            int bcIndex = tempBCIndices[faceIdx] - 1; 
            if (bcIndex < 0 || bcIndex >= (int)bcNameList.size()) {
                bcIndex = 0; 
            }
            std::string bcName = bcNameList[bcIndex];

            int sortedCellIdx = hashIt->second.first + 1;
            int localFaceIdx = hashIt->second.second;
            boundaryFaces[bcName].emplace_back(sortedCellIdx, localFaceIdx);
        }

        for (size_t faceIdx = 0; faceIdx < surfMesh.quads.size(); ++faceIdx) {
            const auto &quad = surfMesh.quads[faceIdx];
            std::vector<int> faceVerts = {quad[0], quad[1], quad[2], quad[3]};
            std::sort(faceVerts.begin(), faceVerts.end());

            size_t seed = faceVerts.size();
            for (int v : faceVerts) {
                seed ^= std::hash<int>()(v) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            }

            auto hashIt = faceHashToCellInfo.find(seed);
            if (hashIt == faceHashToCellInfo.end()) {
                continue;
            }

            size_t globalFaceIdx = surfMesh.tris.size() + faceIdx;
            int bcIndex = tempBCIndices[globalFaceIdx] - 1; 
            if (bcIndex < 0 || bcIndex >= (int)bcNameList.size()) {
                bcIndex = 0; 
            }
            std::string bcName = bcNameList[bcIndex];

            int sortedCellIdx = hashIt->second.first + 1;
            int localFaceIdx = hashIt->second.second;
            boundaryFaces[bcName].emplace_back(sortedCellIdx, localFaceIdx);
        }
        int emptyBCNameCount = 0;
        for (const auto &bcName : bcNameList) {
            auto it = boundaryFaces.find(bcName);
            if (it == boundaryFaces.end() || it->second.empty()) {
                emptyBCNameCount++; 
            }
        }
        blockPartitionCount = std::max(1, ((int)bcNameList.size() - emptyBCNameCount));
        tempCellFaces.clear();
        faceHashToCellInfo.clear();
    }

    void sortCellsByType()
    {
        originalToSortedIndex.resize(globalCells.size());
        std::iota(originalToSortedIndex.begin(), originalToSortedIndex.end(), 0);

        std::vector<int> tempIndices(originalToSortedIndex);
        std::sort(tempIndices.begin(), tempIndices.end(), [this](int idxA, int idxB) {
            return getCellTypePriority(globalCells[idxA].cellType) <
                   getCellTypePriority(globalCells[idxB].cellType);
        });

        std::vector<Cell> tempCells(globalCells.size());
        for (size_t i = 0; i < tempCells.size(); ++i) {
            tempCells[i] = std::move(globalCells[tempIndices[i]]);
            tempCells[i].originalIndex = tempIndices[i];
        }
        globalCells.swap(tempCells);
        originalToSortedIndex.swap(tempIndices);

        tempCells.clear();
    }

    void preprocessCellVertexLists()
    {
        cellVertexLists.clear();
        cellVertexLists.reserve(globalCells.size());
        sortedCellIdToGlobalIdx.clear();

        for (size_t i = 0; i < globalCells.size(); ++i) {
            const auto &cell = globalCells[i];
            std::vector<int> sortedVertices = cell.vertexIndices;
            std::sort(sortedVertices.begin(), sortedVertices.end());
            cellVertexLists.push_back(sortedVertices);
            sortedCellIdToGlobalIdx.insert(std::make_pair(i + 1, static_cast<int>(i)));
        }
    }

    bool cellsShareCommonPoint(int sortedCellIdA, int sortedCellIdB)
    {
        auto itA = sortedCellIdToGlobalIdx.find(sortedCellIdA);
        auto itB = sortedCellIdToGlobalIdx.find(sortedCellIdB);
        if (itA == sortedCellIdToGlobalIdx.end() || itB == sortedCellIdToGlobalIdx.end()) {
            return false;
        }
        int idxA = itA->second;
        int idxB = itB->second;

        const std::vector<int> &listA = cellVertexLists[idxA];
        const std::vector<int> &listB = cellVertexLists[idxB];
        const std::vector<int> &targetList = (listA.size() <= listB.size()) ? listA : listB;
        const std::vector<int> &searchList = (listA.size() <= listB.size()) ? listB : listA;

        for (int targetVertex : targetList) {
            if (std::binary_search(searchList.begin(), searchList.end(), targetVertex)) {
                return true;
            }
        }
        return false;
    }

    std::vector<std::pair<int, int>> topologicalSortWallFaces(
        const std::vector<std::pair<int, int>> &originalFaces)
    {
        if (originalFaces.empty()) {
            return {};
        }

        std::vector<std::pair<int, int>> sortedFaces;
        std::vector<bool> used(originalFaces.size(), false);

        sortedFaces.push_back(originalFaces[0]);
        used[0] = true;
        int lastCellId = originalFaces[0].first;

        while (sortedFaces.size() < originalFaces.size()) {
            bool found = false;
            for (size_t i = 0; i < originalFaces.size(); ++i) {
                if (used[i]) {
                    continue;
                }
                int currentCellId = originalFaces[i].first;
                if (cellsShareCommonPoint(lastCellId, currentCellId)) {
                    sortedFaces.push_back(originalFaces[i]);
                    used[i] = true;
                    lastCellId = currentCellId;
                    found = true;
                    break;
                }
            }
            if (!found) {
                for (size_t i = 0; i < originalFaces.size(); ++i) {
                    if (!used[i]) {
                        sortedFaces.push_back(originalFaces[i]);
                        used[i] = true;
                        lastCellId = originalFaces[i].first;
                        found = true;
                        break;
                    }
                }
            }
        }

        return sortedFaces;
    }

    int getTetraCount() const
    {
        return std::count_if(globalCells.begin(), globalCells.end(), [](const Cell &c) {
            return c.cellType == 10;
        });
    }
    int getWedgeCount() const
    {
        return std::count_if(globalCells.begin(), globalCells.end(), [](const Cell &c) {
            return c.cellType == 13;
        });
    }
    int getHexCount() const
    {
        return std::count_if(globalCells.begin(), globalCells.end(), [](const Cell &c) {
            return c.cellType == 12;
        });
    }
    int getPyramidCount() const
    {
        return std::count_if(globalCells.begin(), globalCells.end(), [](const Cell &c) {
            return c.cellType == 14;
        });
    }
    int getTotalVertices() const { return static_cast<int>(globalVertices.size()); }
    int getTotalCells() const { return static_cast<int>(globalCells.size()); }
    int getBlockCount() const { return static_cast<int>(blockCellCounts.size()); }
    int getBlockPartitionCount() const { return blockPartitionCount; }

    bool writeHeader(std::ofstream &file)
    {
        if (!file.is_open()) {
            return false;
        }
        file << "1128683573\n";
        file << "Version number: 5.6D\n";
        file << getTotalVertices() << " " << getTetraCount() << " " << getWedgeCount() << " "
             << getHexCount() << " " << getPyramidCount() << " " << getBlockCount() << " "
             << getBlockPartitionCount() << "\n";
        return true;
    }

    bool writeGlobalVertices(std::ofstream &file)
    {
        if (!file.is_open()) {
            return false;
        }
        file << std::defaultfloat << std::setprecision(15);
        for (const auto &pt : globalVertices) {
            file << pt.x << " " << pt.y << " " << pt.z << "\n";
        }
        return true;
    }

    bool writeGlobalCells(std::ofstream &file)
    {
        if (!file.is_open()) {
            return false;
        }
        for (const auto &cell : globalCells) {
            if (cell.vertexIndices.empty()) {
                continue;
            }
            file << " ";
            int nodeCount = static_cast<int>(cell.vertexIndices.size());

            if (cell.cellType == 12 && nodeCount == 8) {
                std::vector<int> targetIndices = {0, 1, 3, 2, 4, 5, 7, 6};
                for (int i = 0; i < 8; ++i) {
                    int idxInCell = targetIndices[i];
                    int globalIdx0 = cell.vertexIndices[idxInCell];
                    int globalIdx1 = globalIdx0 + 1;

                    if (globalIdx1 < 1 || globalIdx1 > getTotalVertices()) {
                        file << "\n";
                        goto nextCell;
                    }

                    file << globalIdx1 << (i == 7 ? "\n" : " ");
                }
            } else {
                for (int i = 0; i < nodeCount; ++i) {
                    int globalIdx = cell.vertexIndices[i] + 1;
                    if (globalIdx < 1 || globalIdx > getTotalVertices()) {
                        file << "\n";
                        goto nextCell;
                    }
                    file << globalIdx << (i == nodeCount - 1 ? "\n" : " ");
                }
            }
        nextCell:;
        }
        return true;
    }

    bool TiGER::CFX5Writer::writeBlocks(std::ofstream &file, const TiGER::SurfaceMesh &surfMesh)
    {
        if (!file.is_open()) {
            return false;
        }
        int currentCellIdx = 0;
        for (int blockIdx = 0; blockIdx < getBlockCount(); ++blockIdx) {
            int cellCount = blockCellCounts[blockIdx];
            if (currentCellIdx + cellCount > getTotalCells()) {
                return false;
            }

            std::vector<std::string> bcNames;
            for (const auto &bcPair : surfMesh.bc.entity_to_boundary) {
                bcNames.push_back(removeBC1OnPrefix(bcPair.second.second));
            }
            std::string blockName;
            if (!bcNames.empty()) {
                blockName = bcNames.back();
            } else {
                blockName = "block" + std::to_string(blockIdx + 1);
            }
            file << cellCount << " " << blockName << "\n";

            int cellsWritten = 0;
            while (cellsWritten < cellCount) {
                file << " ";
                int writeCount = std::min(10, cellCount - cellsWritten);
                for (int i = 0; i < writeCount; ++i) {
                    int globalCellIndex = (currentCellIdx + cellsWritten + i) + 1;
                    file << globalCellIndex;
                    if (i != writeCount - 1) {
                        file << " ";
                    }
                }
                file << "\n";
                cellsWritten += writeCount;
            }

            currentCellIdx += cellCount;
        }
        return true;
    }

    bool TiGER::CFX5Writer::writeBlockAttributes(std::ofstream &file, const SurfaceMesh &surfMesh)
    {
        if (!file.is_open()) {
            return false;
        }

        findBoundaryFaces(surfMesh);
        preprocessCellVertexLists();

        std::vector<std::pair<std::string, std::vector<std::pair<int, int>>>> bcPairs(
            boundaryFaces.begin(),
            boundaryFaces.end());

        for (int blockIdx = 0; blockIdx < getBlockCount(); ++blockIdx) {
            std::string blockPrefix = "block" + std::to_string(blockIdx + 1);

            for (size_t bcIdx = 0; bcIdx < bcPairs.size(); ++bcIdx) {
                const auto &bcPair = bcPairs[bcIdx];
                int faceCount = static_cast<int>(bcPair.second.size());
                if (faceCount == 0) {
                    continue;
                }

                std::vector<std::pair<int, int>> sortedFaces = bcPair.second;

                file << faceCount << " " << removeBC1OnPrefix(bcPair.first) << "\n";

                for (int i = 0; i < faceCount; i += 5) {
                    file << " ";
                    int writeCount = std::min(5, faceCount - i);
                    for (int j = 0; j < writeCount; ++j) {
                        int cellIdx = sortedFaces[i + j].first;
                        int localFaceIdx = sortedFaces[i + j].second;
                        file << cellIdx << " " << localFaceIdx;
                        if (j != writeCount - 1) {
                            file << " ";
                        }
                    }
                    file << "\n";
                }
            }
        }
        return true;
    }

    void resetcfxwriter()
    {
        globalVertices.clear();
        globalCells.clear();
        blockCellCounts.clear();
        blockVertexOffsets.clear();
        originalToSortedIndex.clear();
        cellVertexLists.clear();
        sortedCellIdToGlobalIdx.clear();
        boundaryFaces.clear();
        blockPartitionCount = 1;
    }

    static std::string removeBC1OnPrefix(const std::string &bcName)
    {
        const std::string prefix = "BC1_on_";
        if (bcName.length() >= prefix.length() && bcName.substr(0, prefix.length()) == prefix) {
            return bcName.substr(prefix.length()); 
        }
        return bcName;
    }

public:
    bool writeCFX5(const std::string &path, TiGER::SurfaceMesh &surfMesh, TiGER::VolumeMesh &volMesh)
    {
        resetcfxwriter(); 
        globalVertices.reserve(volMesh.coords.size());
        for (const auto &coord : volMesh.coords) {
            globalVertices.emplace_back(coord[0], coord[1], coord[2]);
        }

        int cellIdx = 0;
        for (const auto &tetra : volMesh.tetras) {
            std::vector<int> indices = {tetra[0], tetra[1], tetra[2], tetra[3]};
            globalCells.emplace_back(indices, 10, cellIdx++);
        }
        for (const auto &prism : volMesh.prisms) {
            std::vector<int> indices = {prism[0], prism[2], prism[1], prism[3], prism[5], prism[4]};
            globalCells.emplace_back(indices, 13, cellIdx++);
        }
        for (const auto &pyramid : volMesh.pyramids) {
            std::vector<int> indices = {pyramid[0], pyramid[1], pyramid[2], pyramid[3], pyramid[4]};
            globalCells.emplace_back(indices, 14, cellIdx++);
        }
        for (const auto &hex : volMesh.hexs) {
            std::vector<int> indices =
                {hex[0], hex[1], hex[2], hex[3], hex[4], hex[5], hex[6], hex[7]};
            globalCells.emplace_back(indices, 12, cellIdx++);
        }

        blockCellCounts.push_back(getTotalCells()); 
        findBoundaryFaces(surfMesh);
        blockVertexOffsets.push_back(0);

        sortCellsByType();

        std::ofstream file(path, std::ios::out | std::ios::trunc);
        if (!file.is_open()) {
            return false;
        }

        if (!writeHeader(file)) {
            file.close();
            return false;
        }
        if (!writeGlobalVertices(file)) {
            file.close();
            return false;
        }
        if (!writeGlobalCells(file)) {
            file.close();
            return false;
        }
        if (!writeBlocks(file, surfMesh)) {
            file.close();
            return false;
        }
        if (!writeBlockAttributes(file, surfMesh)) {
            file.close();
            return false;
        }

        file.close();

        return true;
    }

    void setBlockPartitionCount(int count)
    {
        if (count > 0) {
            blockPartitionCount = count;
        }
    }
};
} // namespace TiGER
