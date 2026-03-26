#pragma once

#include "mesh_reader.h"

#include "cgns_common.h"
#include "cgns_file.h"
#include "cgns_section.h"
#include "cgns_zone.h"
#include "io_parameters.h"

#include <numeric>
#include <unordered_map>

namespace TiGER {
class CGNSReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh,
                      const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(CGNSReader);
        
        parseParameters(args);
        readSingle(path, mesh);

        lastReadTime_ = TiGER_TIMER_END_SEC(CGNSReader);
    }

    void read(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER_TIMER_START(CGNSReader);

        raedMultiple(path, mesh);

        lastReadTime_ = TiGER_TIMER_END_SEC(CGNSReader);
    }

    std::string about() { return "CGNSReader"; }

private:
    void parseParameters(const TiGER::IOParameters &args)
    {
        args_.readBocoBySection = args.readBocoBySection();
    }

    void readSingle(const std::string &path, TiGER::Mesh &mesh)
    {
        TiGER::CGNSFile f(path, CG_MODE_READ);
        f.readBases();

        int nBase = f.nBases();
        if (!nBase) {
            return;
        }

        auto &base = f.getSpecifiedBase(0);
        base.readFamilyBocos();
        base.readZones();

        int nZones = base.nZones();
        if (!nZones) {
            return;
        }
        readOneZone(base.getSpecifiedZone(0), mesh);
    }

    void raedMultiple(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER::CGNSFile f(path, CG_MODE_READ);
        f.readBases();

        int nBase = f.nBases();
        for (int ib = 0; ib < nBase; ++ib) {
            auto &base = f.getSpecifiedBase(ib);
            base.readFamilyBocos();

            base.readZones();
            int nZones = base.nZones();
            mesh.resize(nZones);
            for (int iz = 0; iz < nZones; ++iz) {
                auto &zone = base.getSpecifiedZone(iz);
                readOneZone(zone, mesh[iz]);
            }
        }
    }

    void readOneZone(TiGER::CGNSZone &zone, TiGER::Mesh &mesh)
    {
        std::vector<std::vector<int>> attributes(3);

        zone.readCoord();
        int nCoords = zone.nCoords();
        for (int ic = 0; ic < nCoords; ++ic) {
            auto &coord = zone.getSpecifiedCoord(ic);
            if (coord.coord().rows() > mesh.points.rows()) {
                mesh.points.conservativeResize(coord.coord().rows(), nCoords);
            }
            mesh.points.col(ic) = coord.coord();
        }

        zone.readSections();
        std::unordered_map<cgsize_t, int> bcIdMap;
        if (args_.readBocoBySection) {
            setBocoBySection(zone, mesh, bcIdMap);
        } else {
            setBoco(zone, mesh, bcIdMap);
        }

        int nSections = zone.nSections();
        for (int is = 0; is < nSections; ++is) {
            auto &section = zone.getSpecifiedSection(is);
            auto &type = section.type();
            if (type == CGNS_ENUMV(MIXED) || type == CGNS_ENUMV(NGON_n) ||
                type == CGNS_ENUMV(NFACE_n)) {
                extractPolyElemToMesh(section, bcIdMap, attributes, mesh);
            } else {
                extractElemToMesh(section, bcIdMap, attributes, mesh);
            }
        }

        std::vector<int> attributeList;
        for (const auto &attribute : attributes) {
            attributeList.insert(attributeList.end(), attribute.begin(), attribute.end());
        }
        auto &matrix = mesh.cellMi["attribute_cell_int"];
        matrix.resize(attributeList.size(), 1);
        for (size_t i = 0; i < attributeList.size(); ++i) {
            matrix(i, 0) = attributeList[i];
        }
    }

    void setBocoBySection(TiGER::CGNSZone &zone,
                          TiGER::Mesh &mesh,
                          std::unordered_map<cgsize_t, int> &bcIdMap)
    {
        int sections = zone.nSections();
        for (int is = 1; is < sections; ++is) {
            auto &section = zone.getSpecifiedSection(is);
            auto &start = section.start();
            auto &end = section.end();

            for (cgsize_t i = start; i < end; ++i) {
                bcIdMap[i] = is - 1;
            }
            mesh.bcMap.add_entity_to_boundary(is - 1,
                                              TiGER::BoundaryCondition::Null,
                                              section.name());
            mesh.bcMap.location(TiGER::GridLocation::CellInt);
        }
    }

    void setBoco(TiGER::CGNSZone &zone,
                 TiGER::Mesh &mesh,
                 std::unordered_map<cgsize_t, int> &bcIdMap)
    {
        zone.readBocos();
        int nBocos = zone.nBocos();
        for (int ibc = 0; ibc < nBocos; ++ibc) {
            auto &boco = zone.getSpecifiedBoco(ibc);
            auto &location = boco.location();
            std::string name = boco.name();
            TiGER::BoundaryCondition type = TiGER::convertTiGERBCType(boco.type());
            int id = boco.BC();
            mesh.bcMap.add_entity_to_boundary(id, type, name);

            auto &ptsetType = boco.ptsetType();
            auto &pnts = boco.pnts();
            auto &npnts = boco.npnts();
            if (ptsetType == CGNS_ENUMV(ElementList) ||
                ptsetType == CGNS_ENUMV(PointList) && location == CGNS_ENUMV(FaceCenter)) {
                for (cgsize_t i = 0; i < npnts; ++i) {
                    bcIdMap[pnts[i]] = id;
                }
                mesh.bcMap.location(TiGER::GridLocation::CellInt);
            } else if (ptsetType == CGNS_ENUMV(ElementRange) ||
                       ptsetType == CGNS_ENUMV(PointRange) && location == CGNS_ENUMV(FaceCenter)) {
                for (cgsize_t i = pnts[0]; i <= pnts[1]; ++i) {
                    bcIdMap[i] = id;
                }
                mesh.bcMap.location(TiGER::GridLocation::CellInt);
            } else if ((ptsetType == CGNS_ENUMV(PointList) ||
                        ptsetType == CGNS_ENUMV(PointRange)) &&
                       location == CGNS_ENUMV(Vertex)) {
                std::unordered_set<cgsize_t> bcNodeSet;
                if (ptsetType == CGNS_ENUMV(PointList)) {
                    for (cgsize_t i = 0; i < npnts; ++i) {
                        bcNodeSet.insert(pnts[i]);
                    }
                } else {
                    for (cgsize_t i = pnts[0]; i <= pnts[1]; ++i) {
                        bcNodeSet.insert(i);
                    }
                }

                int nSections = zone.nSections();
                for (int is = 0; is < nSections; ++is) {
                    auto &section = zone.getSpecifiedSection(is);
                    auto &elements = section.elements();
                    auto &type = section.type();
                    auto &start = section.start();

                    if (type == CGNS_ENUMV(MIXED)) {
                        auto &elemDataSize = section.elemDataSize();
                        for (cgsize_t i = 0, num = 0; i < elemDataSize; num++) {
                            auto etype = static_cast<CGNS_ENUMT(ElementType_t)>(elements[i]);
                            int npe = TiGER::CGNSSection::npe(etype);
                            bool allIn = true;
                            for (int k = 0; k < npe; ++k) {
                                if (bcNodeSet.find(elements[i + 1 + k]) == bcNodeSet.end()) {
                                    allIn = false;
                                    break;
                                }
                            }
                            if (allIn) {
                                bcIdMap[start + num] = id;
                            }
                            i += npe + 1;
                        }
                    } else {
                        int npe = TiGER::CGNSSection::npe(type);
                        int nElems = section.nElements();
                        for (cgsize_t k = 0; k < nElems; ++k) {
                            bool allIn = true;
                            for (int j = 0; j < npe; ++j) {
                                if (bcNodeSet.find(elements[k * npe + j]) == bcNodeSet.end()) {
                                    allIn = false;
                                    break;
                                }
                            }
                            if (allIn) {
                                bcIdMap[start + k] = id;
                            }
                        }
                    }
                }
                mesh.bcMap.location(TiGER::GridLocation::CellInt);
            } else {
                TiGER_WARNING() << "Unsupported combination " << PointSetTypeName[ptsetType]
                                << " and " << GridLocationName[location] << " skipped."
                                << std::endl;
            }
        }

    }

    void extractPolyElemToMesh(TiGER::CGNSSection &section,
                               const std::unordered_map<cgsize_t, int> &bcIdMap,
                               std::vector<std::vector<int>> &attributes,
                               TiGER::Mesh &mesh)
    {
        auto &elements = section.elements();
        auto &nElements = section.nElements();
        auto &elemDataSize = section.elemDataSize();
        auto &offset = section.offset();
        auto &start = section.start();
        std::unordered_map<std::string, std::vector<std::vector<int>>> cells;
        if (section.type() == CGNS_ENUMV(MIXED)) {
            for (cgsize_t i = 0, num = 0; i < elemDataSize; num += 1) {
                auto type = static_cast<CGNS_ENUMT(ElementType_t)>(elements[i]);
                int npe = TiGER::CGNSSection::npe(type);
                std::string meshType = TiGER::convertCGNSElemToMeshType(type);

                auto &cellList = cells[meshType];
                cellList.emplace_back(npe);

                auto &cell = cellList.back();
                auto ord = TiGER::meshToCGNSOrder(type);
                if (ord.empty()) {
                    for (int j = 0; j < npe; ++j) {
                        cell[j] = elements[i + j + 1] - 1;
                    }
                } else {
                    for (int j = 0; j < npe; ++j) {
                        cell[j] = elements[i + ord[j] + 1] - 1;
                    }
                }

                auto bcIt = bcIdMap.find(start + num);
                if (type == CGNS_ENUMV(TRI_3)) {
                    attributes[1].emplace_back((bcIt != bcIdMap.end()) ? bcIt->second : -1);
                } else if (type == CGNS_ENUMV(QUAD_4)) {
                    attributes[2].emplace_back((bcIt != bcIdMap.end()) ? bcIt->second : -1);
                }
                i += npe + 1;
            }
        } else {
            for (cgsize_t i = 0; i < nElements; ++i) {
                std::string meshType = TiGER::convertCGNSElemToMeshType(section.type());
                cgsize_t npe = elements[offset[i]];
                std::vector<int> cell(npe);
                for (int j = 0; j < npe; ++j) {
                    cell[j] = elements[offset[i] + 1 + j] - 1;
                }
                cells[meshType].emplace_back(cell);
                if (section.type() == CGNS_ENUMV(NGON_n)) {
                    auto bcIt = bcIdMap.find(start + i);
                    attributes[0].emplace_back((bcIt != bcIdMap.end()) ? bcIt->second : -1);
                }
            }
        }
        for (const auto &iter : cells) {
            auto it =
                std::find_if(mesh.cells.begin(), mesh.cells.end(), [&](const TiGER::CellBlock &cb) {
                    return cb.type == iter.first;
                });
            if (it == mesh.cells.end()) {
                mesh.cells.emplace_back(iter.first, iter.second);
            } else {
                it->data.insert(it->data.end(), iter.second.begin(), iter.second.end());
            }
        }
    }

    void extractElemToMesh(TiGER::CGNSSection &section,
                           const std::unordered_map<cgsize_t, int> &bcIdMap,
                           std::vector<std::vector<int>> &attributes,
                           TiGER::Mesh &mesh)
    {
        auto &type = section.type();
        auto &elements = section.elements();
        auto &elemDataSize = section.elemDataSize();
        auto &start = section.start();
        int npe = TiGER::CGNSSection::npe(type);
        std::string meshType = TiGER::convertCGNSElemToMeshType(type);
        std::vector<std::vector<int>> cell(elemDataSize / npe, std::vector<int>(npe));
        auto ord = TiGER::meshToCGNSOrder(type);
        for (cgsize_t i = 0; i < elemDataSize; i += npe) {
            if (ord.empty()) {
                for (int j = 0; j < npe; ++j) {
                    cell[i / npe][j] = elements[i + j] - 1;
                }
            } else {
                for (int j = 0; j < npe; ++j) {
                    cell[i / npe][j] = elements[i + ord[j]] - 1;
                }
            }

            auto bcIt = bcIdMap.find(start + i / npe);
            if (type == CGNS_ENUMV(TRI_3)) {
                attributes[1].emplace_back((bcIt != bcIdMap.end()) ? bcIt->second : -1);
            } else if (type == CGNS_ENUMV(QUAD_4)) {
                attributes[2].emplace_back((bcIt != bcIdMap.end()) ? bcIt->second : -1);
            }
        }

        auto it = std::find_if(mesh.cells.begin(),
                               mesh.cells.end(),
                               [&](const TiGER::CellBlock &cb) { return cb.type == meshType; });
        if (it == mesh.cells.end()) {
            mesh.cells.emplace_back(meshType, cell);
        } else {
            it->data.insert(it->data.end(), cell.begin(), cell.end());
        }
    }

private:
    struct {
        bool readBocoBySection = false;
    } args_;
};
} // namespace TiGER
