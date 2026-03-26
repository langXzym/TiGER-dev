#pragma once

#include "mesh_writer.h"

#include "common/exception.hpp"
#include "internal/tri_quality_evaluator.h"
#include "tools_utils.hpp"

#include <map>
#include <iomanip>
#include <sstream>

#define NG_CHECK_OPERATION(OP, TYPE, MSG)                   \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

class NGMESHWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(NGMESHWriter);

        writeAscii(path, mesh, args);

        lastWriteTime_ = TiGER_TIMER_END_SEC(NGMESHWriter);
        return true;
    }

    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(NGMESHWriter);
        TiGER_ERROR() << "Multi-mesh reading for .ngmesh is not currently supported" << std::endl;
        lastWriteTime_ = TiGER_TIMER_END_SEC(NGMESHWriter);
        return false;
    }

    std::string about() { return "NGMESHWriter"; }

private:
    void writeAscii(const std::string &path,
                    const TiGER::Mesh &mesh,
                    const TiGER::IOParameters &args)
    {
        std::ofstream f(path);
        f << std::scientific << std::setprecision(14);
        NG_CHECK_OPERATION(!f.is_open(), Error, path);
        f << "unencryptedASC" << "\n";
        f << "begin_mesh_data" << "\n";
        f << "fileformat= ng01 Major= 3 Minor= 0 Point= 2" << "\n";
        f << "comment No Comment" << "\n";
        f << "mesh_name " << "tiger_mesh" << "\n";
        f << "Stitching_status " << -1 << "\n";
        f << "Meshing_status " << 0 << "\n";
        f << "PullPtsToTrueSurfFlag " << 1 << "\n";
        f << "user_unit_name " << "mm" << "\n";
        f << "user_units_per_one_meter " << std::setw(2) << " " << 1000.0 << "\n";
        f << "distance_tol " << std::setw(2) << " " << 1E-11 << "\n";
        f << "non_dim_tol " << std::setw(2) << " " << 1E-12 << "\n";

        std::vector<Eigen::Vector3d> pts;
        pts.reserve(mesh.points.rows());
        for (int i = 0; i < mesh.points.rows(); ++i) {
            pts.emplace_back(mesh.points.row(i));
        }
        writeBBox(f, pts);
        initInfo(f, mesh);

        writeBodyData(f, mesh, args);
        writePointData(f, mesh.points, args);
        writeFacetData(f, mesh, args);
        writeVolElementData(f, mesh, args);

        f << "end_mesh_data" << "\n";
    }

    void initInfo(std::ofstream &f, const TiGER::Mesh &mesh)
    {
        info_.npoints = mesh.points.rows();
        for (const auto &cellBlock : mesh.cells) {
            if (cellBlock.dim == 2) {
                info_.nsurfElems += cellBlock.size();
            } else if (cellBlock.dim == 3) {
                info_.nvolElems += cellBlock.size();
            }
        }

        const auto &regions = mesh.cellMi.at("regions");
        const auto &attr = mesh.cellMi.at("attribute_cell_int");
        for (size_t i = 0; i < info_.nsurfElems; ++i) {
            info_.nfacesOnRegions[regions(i, 0)].emplace_back(static_cast<int>(i));
            info_.nfacesOnBody[attr(i, 0)].emplace_back(regions(i, 0));
        }
        info_.nfacets = info_.nfacesOnRegions.size();

        for (size_t i = info_.nsurfElems; i < info_.nvolElems; ++i) {
            size_t pos = i + info_.nsurfElems;
            info_.nvelemsOnBody[regions(pos, 0)].emplace_back(
                static_cast<int>(i - info_.nsurfElems));
        }
        info_.nbodies = info_.nfacesOnBody.size();
        for (auto it = info_.nfacesOnBody.begin(); it != info_.nfacesOnBody.end(); ++it) {
            auto &vec = it->second;
            std::sort(vec.begin(), vec.end());
            vec.erase(std::unique(vec.begin(), vec.end()), vec.end());
        }

        f << "nbodies " << info_.nbodies << '\n';
        f << "nfacets " << info_.nfacets << '\n';
        f << "npoints " << info_.npoints << '\n';
        f << "n_surf_elems " << info_.nsurfElems << '\n';
        f << "n_vol_elems " << info_.nvolElems << '\n';
        f << "MeshSizeQualityBalance " << info_.meshSizeQualityBalance << '\n';
    }

    void writeBBox(std::ofstream &f, const std::vector<Eigen::Vector3d> &pts)
    {
        Eigen::Vector3d minPt = pts[0];
        Eigen::Vector3d maxPt = pts[0];
        for (const auto &pt : pts) {
            minPt = minPt.cwiseMin(pt);
            maxPt = maxPt.cwiseMax(pt);
        }

        f << "bbox_xmin " << std::setw(2) << " " << minPt.x() << '\n';
        f << "bbox_ymin " << std::setw(2) << " " << minPt.y() << '\n';
        f << "bbox_zmin " << std::setw(2) << " " << minPt.z() << '\n';
        f << "bbox_xmax " << std::setw(2) << " " << maxPt.x() << '\n';
        f << "bbox_ymax " << std::setw(2) << " " << maxPt.y() << '\n';
        f << "bbox_zmax " << std::setw(2) << " " << maxPt.z() << '\n';
    }

    void writeBodyData(std::ofstream &f, const TiGER::Mesh &mesh, const TiGER::IOParameters &param)
    {
        f << "begin_body_data" << "\n";
        for (auto it = info_.nfacesOnBody.begin(); it != info_.nfacesOnBody.end(); ++it) {
            auto bodyId = it->first;
            auto &faceList = it->second;
            std::string bodyName = (bodyId == 0) ? "background" : ("body_" + std::to_string(bodyId));
            f << "body_id " << bodyId << " body_name " << bodyName
              << " num_shells 1 sheet_body_flag 0 nfaces_on_body " << faceList.size()
              << " nvelems_on_body " << info_.nvelemsOnBody.at(bodyId).size()
              << " MeshSizeQualityBalance " << info_.meshSizeQualityBalance << "\n";
            f << "face_ids ";
            for (size_t i = 0; i < faceList.size(); ++i) {
                f << " " << faceList[i];
            }
            f << " \n";

            auto pos = std::find_if(mesh.cells.begin(), mesh.cells.end(), [](const CellBlock &cb) {
                return cb.type == "tetra";
            });
            std::vector<Eigen::Vector3d> pts;
            pts.reserve(pos->size() * 4);
            for (size_t i = 0; i < faceList.size(); ++i) {
                for (auto k : info_.nfacesOnRegions[faceList[i]]) {
                    for (int j = 0; j < 4; ++j) {
                        int ptId = pos->data[k][j];
                        pts.emplace_back(mesh.points.row(ptId));
                    }
                }
            }

            writeBBox(f, pts);
        }

        f << "end_body_data" << "\n";
    }

    void writePointData(std::ofstream &f,
                        const Eigen::MatrixXd &points,
                        const TiGER::IOParameters &param)
    {
        f << "begin_point_data" << "\n";
        for (int i = 0; i < points.rows(); ++i) {
            std::ostringstream oss_x, oss_y, oss_z;
            oss_x << std::scientific << std::setprecision(14) << points(i, 0);
            oss_y << std::scientific << std::setprecision(14) << points(i, 1);
            oss_z << std::scientific << std::setprecision(14) << points(i, 2);
            std::string x_str = oss_x.str();
            std::string y_str = oss_y.str();
            std::string z_str = oss_z.str();
            f << "pid " << i + 1 << " coords " << x_str << " " << y_str << " " << z_str << "\n";
        }
        f << "end_point_data" << "\n";
    }

    void writeFacetData(std::ofstream &f, const TiGER::Mesh &mesh, const TiGER::IOParameters &param)
    {
        f << "begin_facet_data" << "\n";

        auto pos = std::find_if(mesh.cells.begin(), mesh.cells.end(), [](const CellBlock &cb) {
            return cb.type == "triangle";
        });
        size_t facetId = 1;
        size_t seid = 1;
        for (auto it = info_.nfacesOnRegions.begin(); it != info_.nfacesOnRegions.end(); ++it) {
            auto faceIds = it->first;
            auto &faceList = it->second;
            double area = 0.0;
            std::vector<Eigen::Vector3d> pts;
            pts.reserve(faceList.size() * 3);
            for (auto faceIdx : faceList) {
                area += TriQualityEvaluator::area(mesh.points.row(pos->data[faceIdx][0]),
                                                  mesh.points.row(pos->data[faceIdx][1]),
                                                  mesh.points.row(pos->data[faceIdx][2]));
                pts.emplace_back(mesh.points.row(pos->data[faceIdx][0]));
                pts.emplace_back(mesh.points.row(pos->data[faceIdx][1]));
                pts.emplace_back(mesh.points.row(pos->data[faceIdx][2]));
            }
            f << "facet_id " << facetId << " Planar_flag 1 n_surf_elems " << faceList.size()
              << " nfaces_on_facet 1 ref_area_of_facet " << std::setw(2) << " " << area
              << " MeshSizeQualityBalance 1 FacetImportanceLevel 1 face_ids " << std::setw(2) << " " << faceIds << "\n";
            writeBBox(f, pts);
            for (const auto &faceIdx : faceList) {
                f << "seid " << (seid++) << " facet_id " << facetId << " nv " << 3 << " vert_ids "
                  << pos->data[faceIdx][0] + 1 << " " << pos->data[faceIdx][1] + 1 << " "
                  << pos->data[faceIdx][2] + 1 << "\n";
            }
            facetId++;
        }

        f << "end_facet_data" << "\n";
    }

    void writeVolElementData(std::ofstream &f,
                             const TiGER::Mesh &mesh,
                             const TiGER::IOParameters &param)
    {
        f << "begin_vol_element_data" << "\n";

        auto pos = std::find_if(mesh.cells.begin(), mesh.cells.end(), [](const CellBlock &cb) {
            return cb.type == "tetra";
        });
        size_t veid = 1;
        for (auto it = info_.nvelemsOnBody.begin(); it != info_.nvelemsOnBody.end(); ++it) {
            auto bodyId = it->first;
            auto &veList = it->second;
            for (auto veIdx : veList) {
                f << "veid " << (veid++) << " body_id " << bodyId << " nv " << 4 << " vert_ids "
                  << pos->data[veIdx][0] + 1 << " " << pos->data[veIdx][1] + 1 << " "
                  << pos->data[veIdx][2] + 1 << " " << pos->data[veIdx][3] + 1 << " locked " << 0
                  << "\n";
            }
        }
        f << "begin_eff_vol_ratio" << "\n";
        f << "end_eff_vol_ratio" << "\n";
        f << "end_vol_element_data" << "\n";
    }

    struct {
        size_t nbodies = 0;
        std::map<int, std::vector<int>> nfacesOnBody;
        std::map<int, std::vector<int>> nvelemsOnBody;

        size_t nfacets = 0;
        std::map<int, std::vector<int>> nfacesOnRegions;

        size_t npoints = 0;
        size_t nsurfElems = 0;
        size_t nvolElems = 0;
        size_t meshSizeQualityBalance = 1;
    } info_;
};
} // namespace TiGER
