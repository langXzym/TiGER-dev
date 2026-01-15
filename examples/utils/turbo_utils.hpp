#pragma once
#include "load_yaml.hpp"
#include "test_load_vtk.hpp"
#include "tiger.h"
#include "tools.h"
#include <Eigen/Dense>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#define M_PI 3.14159265358979323846

namespace turbo {

struct MeshParam {
    TiGER::IsotropicSurfaceParametersTri surfaceArgs;
    TiGER::BoundaryLayerParameters boundaryLayerArgs;
    TiGER::TetrahedraParameters tetArgs;
    TiGER::generateStlParameters stlArgs;
    TiGER::BackGroundParameters sizeFieldArgs;
    TiGER::readModelParameters readModelArgs;
    TiGER::CurveParameters lineMeshArgs;
};

struct MeshProp {

    TiGER::Geometry geometry;
    TiGER::SurfaceMesh globalSurfaceMesh;
    TiGER::SurfaceMesh stl;
    TiGER::VolumeMesh globalVolumeMesh;
    TiGER::SizingManager sizingManager;
    TiGER::SurfaceMesh symmetryMissingMesh;
    TiGER::SurfaceMesh globalTetSurface;
    TiGER::SurfaceMesh surfaceFromVolume;
    TiGER::SurfaceMesh boundarySurfaceMesh;
    TiGER::SurfaceMesh boundaryTopSurfaceMesh;
    TiGER::VolumeMesh boundaryVolumeMesh;
    TiGER::VolumeMesh tetVolumeMesh;

    std::vector<TiGER::SurfaceMesh> localSurfaceMesh;
    std::vector<TiGER::LineMesh> lineMesh;
    std::vector<TiGER::SurfaceMesh> surfaceMeshForTetLocal;
    std::vector<std::shared_ptr<TiGER::GeometrySurface>> surfaces;
    std::vector<TiGER::LineMesh> wholeLinemesh;
    TiGER::SizingFunction sizeField;
    std::vector<int> trisBoundaryPointL2g;
};

struct InterMediate {
    std::string outputPath;
    Eigen::Matrix3d rotation;
    Eigen::Vector3d translation;

    std::unordered_map<int, int> periodicCurve;
    std::unordered_map<int, int> periodicSurface;
};

struct Args {
    double hmax;   // 单元最大尺寸
    double hmin;   // 单元最小尺寸
    double htheta; // 曲率自适应
    double hbeta;  // 过渡率
    std::vector<std::pair<std::array<std::array<double, 3>, 2>, TiGER::LineSourceParameters>>
        lineSources;
    std::vector<std::pair<std::array<double, 3>, TiGER::PointSourceParameters>> pointSources;
    std::vector<std::pair<int, double>> faceSize;
    std::vector<std::pair<std::pair<int, int>, double>> curveSize;

    // 边界条件
    std::vector<int> symmetrySurface; // 对称面边界条件
    std::vector<int> wallSurface;     // 物面边界条件
    std::vector<int> farSurface;      // 远场边界条件
    std::vector<int> sourceSurface;   // 周期源面边界条件
    std::vector<int> targetSurface;   // 周期目标面边界条件
    std::vector<int> inlet;
    std::vector<int> outlet;
    std::vector<int> shroud;
    std::vector<int> hub;
    std::vector<int> blade;
    std::vector<int> vane;
    std::vector<int> vaneInlet;
    std::vector<int> vaneOutlet;

    // 边界层控制
    int boundaryLayerNumber; // 边界层层数
    double firstLayerLength; // 边界层初始高度
    double growthRatio;      // 边界层增长率

    // 用户参数
    int bladeNumber;               // 旋转角度
    double translationDistance;    // 平移距离
    Eigen::Vector3d axisDirection; // 平移/旋转轴
    bool symmetryOptimize = false; // 是否在对称面重构时去除短边
    bool curveTransition = false;  // 对称面线网格过渡

    std::unordered_map<int, std::string> nameInflect;

    std::string geometryPath;
    std::string fileDirectory;
    std::string geometryBaseName;
};

int buildPeriodicRelation(const Args &, const MeshProp &, InterMediate &);

int setParameter(const std::unique_ptr<InputArgs> &,
                 const MeshProp &,
                 MeshParam &,
                 InterMediate &,
                 Args &);

int loadGeometry(const Args &, MeshParam &, MeshProp &);

int setSizingManager(const Args &, MeshParam &, MeshProp &);

int generatePeriodicSurfaceMesh(const Args &, MeshProp &, InterMediate &);

int generateBoundaryLayer(const Args &, const InterMediate &, MeshProp &, MeshParam &);

int symmetryOptimize(const Args &, MeshProp &, InterMediate &);

int generateVolumeMesh(const Args &, MeshProp &, InterMediate &, MeshParam &);

int outputMesh(const Args &, const InterMediate &, MeshProp &);

std::string getFilePath(const std::string &);
std::string getFileBaseName(const std::string &);

std::array<double, 3> vector_addition(std::array<double, 3> vector_a, Eigen::Vector3d vector_b)
{
    std::array<double, 3> vector_c;
    for (int i = 0; i < 3; i++) {
        vector_c[i] = vector_a[i] + vector_b[i];
    }
    return vector_c;
}

std::array<double, 3> mat_multiply_vec(Eigen::Matrix3d matrix_, std::array<double, 3> vec)
{
    Eigen::Vector3d temp(vec[0], vec[1], vec[2]);
    temp = matrix_ * temp;
    std::array<double, 3> ans{temp.x(), temp.y(), temp.z()};
    return ans;
}

double vector_differ(std::array<double, 3> vector_a, std::array<double, 3> vector_b)
{
    Eigen::Vector3d va(vector_a[0], vector_a[1], vector_a[2]);
    Eigen::Vector3d vb(vector_b[0], vector_b[1], vector_b[2]);
    double ans = (va - vb).norm();
    return ans;
}

void curveAssemble(const Args &args, double eps, MeshProp &prop, InterMediate &mediate)
{

    std::unordered_map<int, bool> targetPeriodicCurve;
    for (auto i : args.targetSurface) {
        for (auto j : prop.geometry.topo_surf_to_curves_[i]) {
            targetPeriodicCurve[j] = true;
        }
    }
    std::unordered_set<int> finished_process;
    for (int i = 0; i < prop.geometry.surfaces_.size(); i++) {
        if (mediate.periodicSurface.find(i) == mediate.periodicSurface.end()) {
            for (auto j : prop.geometry.topo_surf_to_curves_[i]) {
                if (targetPeriodicCurve[j]) {
                    std::array<double, 3> periodic_end_coord = prop.lineMesh[j].coord.back();
                    std::array<double, 3> periodic_start_coord = prop.lineMesh[j].coord[0];
                    for (auto k : prop.geometry.topo_surf_to_curves_[i]) {
                        if (mediate.periodicCurve.find(k) == mediate.periodicCurve.end() &&
                            finished_process.find(k) == finished_process.end()) {
                            if (vector_differ(periodic_start_coord, prop.lineMesh[k].coord[0]) <
                                eps) {
                                prop.lineMesh[k].coord[0] = periodic_start_coord;
                                finished_process.insert(k);
                            }
                            if (vector_differ(periodic_end_coord, prop.lineMesh[k].coord[0]) <
                                eps) {
                                prop.lineMesh[k].coord[0] = periodic_end_coord;
                                finished_process.insert(k);
                            }
                            if (vector_differ(periodic_start_coord, prop.lineMesh[k].coord.back()) <
                                eps) {
                                prop.lineMesh[k].coord.back() = periodic_start_coord;
                                finished_process.insert(k);
                            }
                            if (vector_differ(periodic_end_coord, prop.lineMesh[k].coord.back()) <
                                eps) {
                                prop.lineMesh[k].coord.back() = periodic_end_coord;
                                finished_process.insert(k);
                            }
                        }
                    }
                }
            }
        }
    }
}

int buildPeriodicRelation(const Args &args, const MeshProp &prop, InterMediate &mediate)
{
    int status = 0;
    double eps = 0.1;

    // transforamtion matrix
    if (args.bladeNumber) {
        double radians = 2 * M_PI / args.bladeNumber;
        Eigen::AngleAxisd r(radians, args.axisDirection);
        mediate.rotation = r.toRotationMatrix();
        mediate.translation.setZero();
    } else {
        mediate.rotation = Eigen::Matrix3d::Identity();
        mediate.translation = args.axisDirection * args.translationDistance;
    }

    // find periodic relationship
    for (int i = 0; i < args.sourceSurface.size(); i++) {
        mediate.periodicSurface[args.sourceSurface[i]] = args.targetSurface[i];
        mediate.periodicSurface[args.targetSurface[i]] = args.sourceSurface[i];
    }
    for (int i = 0; i < args.sourceSurface.size(); i++) {
        int temp_source_surface = args.sourceSurface[i];
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[temp_source_surface].size(); j++) {
            int source_curve_id = prop.geometry.topo_surf_to_curves_[temp_source_surface][j];
            double temp_u_max, temp_u_min, length_max = 1.0, length_min = 0;
            TiGER::mapNormal2Real(prop.geometry.curves_[source_curve_id],
                                         temp_u_max,
                                         length_max);
            TiGER::mapNormal2Real(prop.geometry.curves_[source_curve_id],
                                         temp_u_min,
                                         length_min);
            std::array<double, 3> first_source_point =
                prop.geometry.curves_[source_curve_id]->d0Function(temp_u_min);
            std::array<double, 3> second_source_point =
                prop.geometry.curves_[source_curve_id]->d0Function(temp_u_max);
            std::array<double, 3> first_compute_point =
                vector_addition(mat_multiply_vec(mediate.rotation, first_source_point),
                                mediate.translation);
            std::array<double, 3> second_compute_point =
                vector_addition(mat_multiply_vec(mediate.rotation, second_source_point),
                                mediate.translation);
            for (int k = 0; k < prop.geometry.topo_surf_to_curves_[args.targetSurface[i]].size();
                 k++) {
                int cur_curve_id = prop.geometry.topo_surf_to_curves_[args.targetSurface[i]][k];
                TiGER::mapNormal2Real(prop.geometry.curves_[cur_curve_id],
                                             temp_u_max,
                                             length_max);
                TiGER::mapNormal2Real(prop.geometry.curves_[cur_curve_id],
                                             temp_u_min,
                                             length_min);
                std::array<double, 3> first_cur_point =
                    prop.geometry.curves_[cur_curve_id]->d0Function(temp_u_min);
                std::array<double, 3> second_cur_point =
                    prop.geometry.curves_[cur_curve_id]->d0Function(temp_u_max);
                if (vector_differ(first_cur_point, first_compute_point) < eps &&
                    vector_differ(second_cur_point, second_compute_point) < eps) {
                    {
                        mediate.periodicCurve[cur_curve_id] = source_curve_id;
                        mediate.periodicCurve[source_curve_id] = cur_curve_id;
                    }
                    break;
                } else if (vector_differ(first_cur_point, second_compute_point) < eps &&
                           vector_differ(second_cur_point, first_compute_point) < eps) {
                    {
                        mediate.periodicCurve[cur_curve_id] = source_curve_id;
                        mediate.periodicCurve[source_curve_id] = cur_curve_id;
                    }
                    break;
                }
            }
        }
    }
    return status;
}

int setArgs(const MeshProp &prop, Args &args, MeshParam &param)
{
    int status = 0;
    param.stlArgs.setAngle(1);
    param.stlArgs.setDeflection(0.001);

    if (args.sourceSurface.size()) {
        args.symmetrySurface.insert(args.symmetrySurface.end(),
                                    args.inlet.begin(),
                                    args.inlet.end());
        args.symmetrySurface.insert(args.symmetrySurface.end(),
                                    args.outlet.begin(),
                                    args.outlet.end());
        args.symmetrySurface.insert(args.symmetrySurface.end(),
                                    args.vaneInlet.begin(),
                                    args.vaneInlet.end());
        args.symmetrySurface.insert(args.symmetrySurface.end(),
                                    args.outlet.begin(),
                                    args.outlet.end());
        args.wallSurface.insert(args.wallSurface.end(), args.shroud.begin(), args.shroud.end());
        args.wallSurface.insert(args.wallSurface.end(), args.hub.begin(), args.hub.end());
        // args.wallSurface.insert(args.wallSurface.end(), args.vaneInlet.begin(),
        // args.vaneInlet.end()); args.wallSurface.insert(args.wallSurface.end(),
        // args.vaneOutlet.begin(), args.vaneOutlet.end());
        if (!args.blade.size()) {
            std::unordered_map<int, bool> hashTable;
            for (int i = 0; i < args.symmetrySurface.size(); i++) {
                hashTable[args.symmetrySurface[i]] = true;
            }
            for (int i = 0; i < args.sourceSurface.size(); i++) {
                hashTable[args.sourceSurface[i]] = true;
            }
            for (int i = 0; i < args.targetSurface.size(); i++) {
                hashTable[args.targetSurface[i]] = true;
            }
            for (int i = 0; i < args.wallSurface.size(); i++) {
                hashTable[args.wallSurface[i]] = true;
            }
            for (int i = 0; i < prop.geometry.surfaces_.size(); i++) {
                if (!hashTable[i]) {
                    args.blade.push_back(i);
                }
            }
        }
        args.wallSurface.insert(args.wallSurface.end(), args.blade.begin(), args.blade.end());
    } else {
        if (!args.wallSurface.size()) {
            std::unordered_map<int, bool> hashTable;
            for (int i = 0; i < args.symmetrySurface.size(); i++) {
                hashTable[args.symmetrySurface[i]] = true;
            }
            for (int i = 0; i < args.farSurface.size(); i++) {
                hashTable[args.farSurface[i]] = true;
            }
            for (int i = 0; i < prop.geometry.surfaces_.size(); i++) {
                if (!hashTable[i]) {
                    args.wallSurface.push_back(i);
                }
            }
        }
    }

    if (args.hmax) {
        param.sizeFieldArgs.setsizef_hmax(args.hmax);
    }
    if (args.hmin) {
        param.sizeFieldArgs.setsizef_hmin(args.hmin);
    }
    if (args.htheta) {
        param.sizeFieldArgs.setsizef_theta(args.htheta);
    }
    if (args.hbeta) {
        param.sizeFieldArgs.setsizef_beta(args.hbeta);
    }

    param.boundaryLayerArgs.setvgrid_step_length(args.firstLayerLength);
    param.boundaryLayerArgs.setvgrid_number_of_layer(args.boundaryLayerNumber);
    param.boundaryLayerArgs.setvgrid_ratio(args.growthRatio);
    param.boundaryLayerArgs.setvgrid_multiple_normal(false);
    param.boundaryLayerArgs.setvgrid_aniso_iso_blend(0);
    param.boundaryLayerArgs.setvgrid_output_io(false);

    // args_vmesh.setgrowsize(0.9);
    // args_vmesh.setsize(0.8);    //调密（越小越密）
    // args_vmesh.setnthread(1); //调稀疏
    // args_vmesh.setoptlevel(3);
    param.tetArgs.setoptloop(5);
    param.tetArgs.setoptangle(20);
    param.tetArgs.setoptratio(0.3);
    param.tetArgs.setsize(0.8); // 调密（越小越密）

    return status;
}

std::string getFileBaseName(const std::string &path)
{
    const auto last_slash = [&] {
        auto pos1 = path.find_last_of('/');
        auto pos2 = path.find_last_of('\\');
        if (pos1 == std::string::npos) {
            return pos2;
        }
        if (pos2 == std::string::npos) {
            return pos1;
        }
        return std::max(pos1, pos2);
    }();

    std::string filename = (last_slash == std::string::npos) ? path : path.substr(last_slash + 1);

    const size_t last_dot = filename.find_last_of('.');
    if (last_dot != std::string::npos) {
        if (!(last_dot == 0 && filename.size() > 1)) {
            filename = filename.substr(0, last_dot);
        }
    }

    return filename;
}

std::string getFilePath(const std::string &path)
{
    // 查找最后一个路径分隔符（支持跨平台）
    size_t last_separator = path.find_last_of("/\\");

    // 如果没有路径分隔符，返回当前目录 "."
    if (last_separator == std::string::npos) {
        return ".";
    }

    // 处理根目录情况（如 Unix 的 "/" 或 Windows 的 "C:\"）
    if (last_separator == 0) {
        return path.substr(0, 1);
    }

    // 处理 Windows 盘符情况（如 "C:\"）
    if (last_separator == 2 && path.size() > 2 && path[1] == ':') {
        return path.substr(0, 3);
    }

    // 处理以分隔符结尾的情况（如 "/home/user/"）
    if (last_separator == path.size() - 1) {
        return path.substr(0, last_separator);
    }

    // 返回从开头到最后一个分隔符的路径
    return path.substr(0, last_separator);
}

int setParameter(const std::unique_ptr<InputArgs> &config,
                 const MeshProp &prop,
                 MeshParam &meshParam,
                 InterMediate &mediate,
                 Args &args)
{

    int status = 0;
    // dispose args
    if (auto turboLoaded = dynamic_cast<TurboArgs *>(config.get())) {
        // set Args global
        args.hmin = turboLoaded->global.hmin;
        args.hmax = turboLoaded->global.hmax;
        args.htheta = turboLoaded->global.htheta;
        args.hbeta = turboLoaded->global.hbeta;

        // set args source
        if (turboLoaded->sourceConfig.pointSources.size()) {
            for (const auto &iter : turboLoaded->sourceConfig.pointSources) {
                TiGER::PointSourceParameters pointParam;
                pointParam.setsizef_sizing_value(iter.size);
                pointParam.setsizef_beta(iter.growthRatio);
                std::array<double, 3> point{iter.point.x(), iter.point.y(), iter.point.z()};
                args.pointSources.push_back({point, pointParam});
            }
        }
        if (turboLoaded->sourceConfig.lineSources.size()) {
            for (const auto &iter : turboLoaded->sourceConfig.lineSources) {
                TiGER::LineSourceParameters lineParam;
                lineParam.setsizef_sizing_value(iter.size);
                lineParam.setsizef_beta(iter.growthRatio);
                std::array<double, 3> point1{iter.start.x(), iter.start.y(), iter.start.z()};
                std::array<double, 3> point2{iter.end.x(), iter.end.y(), iter.end.z()};
                args.lineSources.push_back({
                    {point1, point2},
                    lineParam
                });
            }
        }
        if (turboLoaded->sourceConfig.edgeSizes.size()) {
            for (const auto &iter : turboLoaded->sourceConfig.edgeSizes) {
                args.curveSize.push_back({
                    {iter.face1, iter.face2},
                    iter.size
                });
            }
        }
        if (turboLoaded->sourceConfig.faceSizes.size()) {
            for (const auto &iter : turboLoaded->sourceConfig.faceSizes) {
                for (const int id : iter.faceid) {
                    args.faceSize.push_back({id, iter.size});
                }
            }
        }

        // bc
        if (turboLoaded->bcConfig.boundary.size()) {
            for (const auto &iter : turboLoaded->bcConfig.boundary) {
                // args bc
                auto type = iter.type;
                switch (type) {
                    case BoundaryType::WALL:
                    {
                        args.wallSurface.insert(args.wallSurface.end(),
                                                iter.ids.begin(),
                                                iter.ids.end());
                        break;
                    }
                    case BoundaryType::PERIODICA:
                    {
                        args.sourceSurface.insert(args.sourceSurface.end(),
                                                  iter.ids.begin(),
                                                  iter.ids.end());
                        break;
                    }
                    case BoundaryType::PERIODICB:
                    {
                        args.targetSurface.insert(args.targetSurface.end(),
                                                  iter.ids.begin(),
                                                  iter.ids.end());
                        break;
                    }
                    case BoundaryType::SYMMETRY:
                    {
                        args.symmetrySurface.insert(args.symmetrySurface.end(),
                                                    iter.ids.begin(),
                                                    iter.ids.end());
                        break;
                    }
                    case BoundaryType::FARFIELD:
                    {
                        args.farSurface.insert(args.farSurface.end(),
                                               iter.ids.begin(),
                                               iter.ids.end());
                        break;
                    }
                }

                // nameInflect
                for (const int id : iter.ids) {
                    args.nameInflect[id] = iter.name;
                }
            }
        }

        // bl
        args.boundaryLayerNumber = turboLoaded->blConfig.layerNumber;
        args.firstLayerLength = turboLoaded->blConfig.firstLayerLength;
        args.growthRatio = turboLoaded->blConfig.growthRatio;

        // periodic
        args.bladeNumber = turboLoaded->periodicParam.bladeNumber;
        args.axisDirection = turboLoaded->periodicParam.axis;
        args.translationDistance = turboLoaded->periodicParam.translationDistance;
        args.symmetryOptimize = true;

        args.geometryPath = load_file(turboLoaded->path);
        args.geometryBaseName = getFileBaseName(args.geometryPath);
        // args.fileDirectory = getFilePath(args.geometryPath);
        setArgs(prop, args, meshParam);
        return status;
    }
}

int loadGeometry(const Args &args, MeshParam &param, MeshProp &prop)
{
    int status = 0;
    std::string path = args.fileDirectory + '/' + args.geometryPath;
    TiGER::readGeometry(path, prop.geometry, param.readModelArgs);

    return status;
}

int setSizingManager(const Args &args, MeshParam &param, MeshProp &prop)
{
    int status = 0;
    TiGER::tessellateGeometry(prop.geometry,
                               prop.stl,
                               *const_cast<TiGER::generateStlParameters *>(&param.stlArgs));

    prop.stl.attribute_cell_int.resize(prop.stl.tris.size() + prop.stl.quads.size());
    prop.stl.attribute_cell_normal.resize(prop.stl.tris.size() + prop.stl.quads.size());
    prop.stl.attribute_point_normal.resize(prop.stl.tris.size() + prop.stl.quads.size());
    TiGER::writeMesh("STL.vtk", prop.stl);

    std::vector<TiGER::SurfaceMesh> localSurfaceMeshSTL(prop.geometry.surfaces_.size());
    TiGER::BackGroundParameters sizeFiledSTLArgs;
    sizeFiledSTLArgs.setsizef_hmax(5);
    sizeFiledSTLArgs.setsizef_hmin(0.1);
    sizeFiledSTLArgs.setsizef_backgrondmesh(prop.stl);
    TiGER::SizingManager sizingManagerSTL;
    auto bkgmPointerSTL = TiGER::SizingFunc::initBackGroundMeshObject(sizeFiledSTLArgs);
    TiGER::SizingFunc::addSizingHandler(bkgmPointerSTL, sizingManagerSTL);

    // TiGER::size_field::setSizeField(prop.stl, sizeFiledSTLArgs, sizingManagerSTL);
    TiGER::SizingFunction size_field_for_stl =
        [&sizingManagerSTL](const double &x, const double &y, const double &z) {
            double size;
            if (x > 2900 && x < 2990 && y > 30 && y < 90 && z > 360 && z < 375) {
                size = 4.0;
            } else {
                size = TiGER::SizingFunc::getSizingValue(x, y, z, sizingManagerSTL);
                // size = TiGER::size_field::SizingFunction_getSizeAtPoint(x, y, z,
                // sizingManagerSTL);
            }
            return size;
        };

    std::vector<TiGER::LineMesh> linemeshSTL(prop.geometry.curves_.size());

    TiGER::CurveParameters linemeshArgs;
    {
        for (int i = 0; i < prop.geometry.curves_.size(); i++) {
            TiGER::discretize_curve::PCurve_LGrid_Legacy(prop.geometry.curves_[i],
                                                         size_field_for_stl,
                                                         linemeshArgs,
                                                         linemeshSTL[i]);
        }
    }
    TiGER::IsotropicSurfaceParametersTri surfacemeshArgs;
    for (int i = 0; i < prop.geometry.surfaces_.size(); i++) {
        std::vector<TiGER::LineMesh> surfaceBoundary;
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[i].size(); j++) {
            surfaceBoundary.emplace_back(linemeshSTL[prop.geometry.topo_surf_to_curves_[i][j]]);
        }
        TiGER::discretize_surface::PSurf_TGrid_AFT(prop.geometry.surfaces_[i],
                                                   surfaceBoundary,
                                                   surfacemeshArgs,
                                                   size_field_for_stl,
                                                   localSurfaceMeshSTL[i]);
    }

    for (int i = 0; i < localSurfaceMeshSTL.size(); ++i) {
        auto &u = localSurfaceMeshSTL[i];
        u.attribute_cell_int.clear();
        u.attribute_int.clear();
        u.regions.clear();
    }

    TiGER::SurfaceMesh surfaceSTL;
    TiGER::mergeMesh(localSurfaceMeshSTL, surfaceSTL);

    // TODO: delete write mesh
    surfaceSTL.attribute_cell_int.resize(surfaceSTL.tris.size() + surfaceSTL.quads.size());
    surfaceSTL.attribute_cell_normal.resize(surfaceSTL.tris.size() + surfaceSTL.quads.size());
    surfaceSTL.attribute_point_normal.resize(surfaceSTL.tris.size() + surfaceSTL.quads.size());
    TiGER::writeMesh("firstgenerate.vtk", surfaceSTL);
    param.sizeFieldArgs.setsizef_hmax(5);
    param.sizeFieldArgs.setsizef_hmin(0.1);
    param.sizeFieldArgs.setsizef_backgrondmesh(surfaceSTL);
    auto bkgmPointerIter1 = TiGER::SizingFunc::initBackGroundMeshObject(param.sizeFieldArgs);
    // TiGER::size_field::setSizeField(surfaceSTL, param.sizeFieldArgs, prop.sizingManager);
    TiGER::SizingFunc::addSizingHandler(bkgmPointerIter1, prop.sizingManager);

    for (const auto &iter : args.lineSources) {
        auto key = iter.first;
        auto val = iter.second;
        val.setsizef_xyz(key);
        auto linePointer = TiGER::SizingFunc::initSource(val);
        TiGER::SizingFunc::addSizingHandler(linePointer, prop.sizingManager);
        // TiGER::size_field::addLineSource(key, val, prop.sizingManager);
    }
    for (const auto &iter : args.pointSources) {
        auto key = iter.first;
        auto val = iter.second;
        val.setsizef_xyz(key);
        auto pointPointer = TiGER::SizingFunc::initSource(val);
        TiGER::SizingFunc::addSizingHandler(pointPointer, prop.sizingManager);
        // TiGER::size_field::addPointSource(key, val, prop.sizingManager);
    }
    // set faceSize and lineSize
    for (const auto &iter : args.faceSize) {
        TiGER::SizingFunc::setSurfaceSize(bkgmPointerIter1,
                                          iter.first,
                                          iter.second,
                                          prop.sizingManager);
    }

    //for (const auto &iter : args.curveSize) {
    //    TiGER::SizingFunc::setCurveSize(bkgmPointerIter1, iter.first.first, iter.first.second, iter.second, prop.sizingManager);
    //}

    auto &sizingManger = prop.sizingManager;
    prop.sizeField = [&sizingManger](const double &x, const double &y, const double &z) {
        return TiGER::SizingFunc::getSizingValue(x, y, z, sizingManger);
    };

    return status;
}

int generatePeriodicSurfaceMesh(const Args &args, MeshProp &prop, InterMediate &mediate)
{
    int status = 0;

    prop.lineMesh.resize(prop.geometry.curves_.size());
    TiGER::CurveParameters linemeshArgs;
    std::unordered_map<int, bool> finishedCurveMesh;
    for (int i = 0; i < args.sourceSurface.size(); i++) {
        int temp_source_surface = args.sourceSurface[i];
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[temp_source_surface].size(); j++) {
            int temp_source_curve = prop.geometry.topo_surf_to_curves_[temp_source_surface][j];
            int temp_target_curve = mediate.periodicCurve[temp_source_curve];
            if (!finishedCurveMesh[temp_source_curve]) {
                TiGER::discretize_curve::PCurve_LGrid_Legacy(
                    prop.geometry.curves_[temp_source_curve],
                    prop.sizeField,
                    linemeshArgs,
                    prop.lineMesh[temp_source_curve]);
                // TiGER::MESHIO::writeMesh(std::to_string(temp_source_surface)+","+std::to_string(temp_source_curve)+".vtk",
                // prop.lineMesh[temp_source_curve]);
                TiGER::LineMesh target_curve_mesh;
                for (int k = 0; k < prop.lineMesh[temp_source_curve].coord.size(); k++) {
                    std::array<double, 3> temp_coord =
                        mat_multiply_vec(mediate.rotation,
                                         prop.lineMesh[temp_source_curve].coord[k]);
                    for (int l = 0; l < 3; l++) {
                        temp_coord[l] += mediate.translation[l];
                    }
                    target_curve_mesh.coord.push_back(temp_coord);
                }
                prop.lineMesh[temp_target_curve] = target_curve_mesh;
                // TiGER::MESHIO::writeMesh(std::to_string(periodic_surface[temp_source_surface]) +
                // "," + std::to_string(temp_target_curve)+".vtk",
                // prop.lineMesh[temp_target_curve]);
                {
                    finishedCurveMesh[temp_source_curve] = true;
                    finishedCurveMesh[temp_target_curve] = true;
                }
            }
        }
    }

    for (int i = 0; i < prop.geometry.curves_.size(); i++) {
        if (!finishedCurveMesh[i]) {
            TiGER::discretize_curve::PCurve_LGrid_Legacy(prop.geometry.curves_[i],
                                                         prop.sizeField,
                                                         linemeshArgs,
                                                         prop.lineMesh[i]);
            // TiGER::MESHIO::writeMesh(std::to_string(i)+".vtk", prop.lineMesh[i]);
        }
    }

    curveAssemble(args, 0.1, prop, mediate);

    // for (int i = 0; i < prop.geometry.surfaces_.size(); i++) {
    //     TiGER::prop.lineMesh surface_line_mesh;
    //     for (int j = 0; j < prop.geometry.topo_surf_to_curves_[i].size(); j++) {
    //         surface_line_mesh.coord.insert(surface_line_mesh.coord.end(),
    //         prop.lineMesh[prop.geometry.topo_surf_to_curves_[i][j]].coord.begin(),
    //         prop.lineMesh[prop.geometry.topo_surf_to_curves_[i][j]].coord.end());
    //     }
    //     TiGER::MESHIO::writeMesh(std::to_string(i) + "merge.vtk", surface_line_mesh);
    // }

    // generate periodic surface mesh
    prop.localSurfaceMesh.resize(prop.geometry.surfaces_.size());
    TiGER::IsotropicSurfaceParametersTri surfaceMeshArgs;
    std::unordered_map<int, bool> finishedSurfaceMesh;
    for (int i = 0; i < args.sourceSurface.size(); i++) {
        int temp_source_mesh = args.sourceSurface[i];
        int temp_target_mesh = mediate.periodicSurface[temp_source_mesh];
        std::vector<TiGER::LineMesh> surface_boundary;
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[temp_source_mesh].size(); j++) {
            surface_boundary.emplace_back(
                prop.lineMesh[prop.geometry.topo_surf_to_curves_[temp_source_mesh][j]]);
        }
        TiGER::discretize_surface::PSurf_TGrid_AFT(prop.geometry.surfaces_[temp_source_mesh],
                                                   surface_boundary,
                                                   surfaceMeshArgs,
                                                   prop.sizeField,
                                                   prop.localSurfaceMesh[temp_source_mesh]);

        for (int j = 0; j < prop.localSurfaceMesh[temp_source_mesh].coords.size(); j++) {
            std::array<double, 3> temp_coord =
                mat_multiply_vec(mediate.rotation,
                                 prop.localSurfaceMesh[temp_source_mesh].coords[j]);
            for (int l = 0; l < 3; l++) {
                temp_coord[l] += mediate.translation[l];
            }
            prop.localSurfaceMesh[temp_target_mesh].coords.push_back(temp_coord);
        }
        prop.localSurfaceMesh[temp_target_mesh].tris = prop.localSurfaceMesh[temp_source_mesh].tris;
        finishedSurfaceMesh[temp_source_mesh] = true;
        finishedSurfaceMesh[temp_target_mesh] = true;

        // TODO: delete output surfacemesh
        // TiGER::writeMesh("source_" + std::to_string(temp_source_mesh) + ".vtk",
        //                 prop.localSurfaceMesh[temp_source_mesh]);
        // TiGER::writeMesh("target_" + std::to_string(temp_target_mesh) + ".vtk",
        //                 prop.localSurfaceMesh[temp_target_mesh]);
    }

    for (int i = 0; i < prop.geometry.surfaces_.size(); i++) {
        if (!finishedSurfaceMesh[i]) {
            std::vector<TiGER::LineMesh> surface_boundary;
            for (int j = 0; j < prop.geometry.topo_surf_to_curves_[i].size(); j++) {
                surface_boundary.emplace_back(
                    prop.lineMesh[prop.geometry.topo_surf_to_curves_[i][j]]);
                // TiGER::MESHIO::writeMesh(std::to_string(i) + std::to_string(j) + ".vtk",
                // prop.lineMesh[prop.geometry.topo_surf_to_curves_[i][j]]);
            }
            TiGER::discretize_surface::PSurf_TGrid_AFT(prop.geometry.surfaces_[i],
                                                       surface_boundary,
                                                       surfaceMeshArgs,
                                                       prop.sizeField,
                                                       prop.localSurfaceMesh[i]);
        }
    }

    for (auto &u : prop.localSurfaceMesh) {
        u.attribute_cell_int.clear();
        u.attribute_int.clear();
        u.regions.clear();
    }

    TiGER::mergeMesh(prop.localSurfaceMesh, prop.globalSurfaceMesh);

    // TODO: delete output
    prop.globalSurfaceMesh.attribute_cell_int.resize(prop.globalSurfaceMesh.tris.size());
    prop.globalSurfaceMesh.attribute_cell_normal.resize(prop.globalSurfaceMesh.tris.size());
    prop.globalSurfaceMesh.attribute_point_normal.resize(prop.globalSurfaceMesh.tris.size());
    TiGER::writeMesh("surfacemesh_for_prism.vtk", prop.globalSurfaceMesh);

    TiGER::resetOrientations(prop.globalSurfaceMesh);
    TiGER::writeMesh("test_prop_globalSurfaceMesh.vtk", prop.globalSurfaceMesh);
    return status;
}

int generateBoundaryLayer(const Args &args,
                          const InterMediate &mediate,
                          MeshProp &prop,
                          MeshParam &param)
{
    // TODO:
    TiGER::writeMesh("surface_for_prism.vtk", prop.globalSurfaceMesh);
    int status = 0;
    for (auto i : args.wallSurface) {
        prop.globalSurfaceMesh.bc[i] = TiGER::BoundaryCondition::Wall;
    }
    for (auto i : args.symmetrySurface) {
        prop.globalSurfaceMesh.bc[i] = TiGER::BoundaryCondition::Symmetry;
    }
    for (auto i : args.sourceSurface) {
        prop.globalSurfaceMesh.bc[i] = TiGER::BoundaryCondition::PeriodicSymmetry;
    }
    for (auto i : args.targetSurface) {
        prop.globalSurfaceMesh.bc[i] = TiGER::BoundaryCondition::PeriodicSymmetry;
    }
    prop.globalSurfaceMesh.attribute_cell_int = prop.globalSurfaceMesh.regions;
    prop.globalSurfaceMesh.attribute_int = prop.globalSurfaceMesh.regions;

    for (int i = 0; i < mediate.rotation.rows(); i++) {
        for (int j = 0; j < mediate.rotation.cols(); j++) {
            prop.globalSurfaceMesh.bc.per_face[3 * i + j] = mediate.rotation(j, i);
        }
    }
    for (int i = 0; i < mediate.translation.size(); i++) {
        prop.globalSurfaceMesh.bc.per_face[9 + i] = mediate.translation[i];
    }

    TiGER::ptgrid_alm::PGrid_ALM(prop.globalSurfaceMesh,
                                     prop.surfaces,
                                     param.boundaryLayerArgs,
                                     prop.boundaryVolumeMesh,
                                     prop.boundarySurfaceMesh,
                                     prop.boundaryTopSurfaceMesh,
                                     prop.trisBoundaryPointL2g);

    // TODO: delete output
    TiGER::writeMesh("boundaryLayerSurface.vtk", prop.boundarySurfaceMesh);
    TiGER::writeMesh("boundaryLayerTopSurfacemesh.vtk", prop.boundaryTopSurfaceMesh);

    return status;
}

void findTopLayerPoints(std::vector<int> &ordered_points,
                        std::unordered_map<int, int> bl_point_topo,
                        std::vector<std::array<int, 3>> &missing_candidate_triangles,
                        std::vector<std::array<int, 3>> &missing_candidate_quads)
{
    std::vector<int> ans;
    int pre_layer_cnt = -2;
    int first_id = 0;
    int second_id = 0;
    int pre_first_id = 0;
    int pre_second_id = 0;
    for (int i = 0; i < ordered_points.size(); i++) {
        int temp = ordered_points[i];
        int layer_cnt = 0;
        if (bl_point_topo.find(temp) == bl_point_topo.end()) {
            first_id = temp;
            second_id = -1;
        }
        while (bl_point_topo.find(temp) != bl_point_topo.end()) {
            second_id = temp;
            temp = bl_point_topo[temp];
            first_id = temp;
            layer_cnt++;
        }
        if (layer_cnt == pre_layer_cnt - 1) {
            std::array<int, 3> temp;
            temp[0] = pre_first_id;
            temp[1] = first_id;
            temp[2] = pre_second_id;
            missing_candidate_triangles.push_back(temp);
        }
        // else if (layer_cnt == pre_layer_cnt) {
        //	if (second_id >= 0 && pre_second_id >= 0) {
        //		missing_candidate_quads.push_back({ pre_first_id ,first_id,second_id });
        //		missing_candidate_quads.push_back({ pre_first_id ,second_id,pre_second_id });
        //	}
        // }
        pre_first_id = first_id;
        pre_second_id = second_id;
        pre_layer_cnt = layer_cnt;
        ans.push_back(temp);
    }
    pre_layer_cnt = -2;
    for (int i = ordered_points.size() - 1; i >= 0; i--) {
        int temp = ordered_points[i];
        int layer_cnt = 0;
        if (bl_point_topo.find(temp) == bl_point_topo.end()) {
            first_id = temp;
        }
        while (bl_point_topo.find(temp) != bl_point_topo.end()) {
            second_id = temp;
            temp = bl_point_topo[temp];
            first_id = temp;
            layer_cnt++;
        }
        if (layer_cnt == pre_layer_cnt - 1) {
            std::array<int, 3> temp;
            temp[0] = pre_first_id;
            temp[1] = first_id;
            temp[2] = pre_second_id;
            missing_candidate_triangles.push_back(temp);
        }
        pre_first_id = first_id;
        pre_second_id = second_id;
        pre_layer_cnt = layer_cnt;
    }
    ordered_points = ans;
}

void regenerate_main_curve(int surface_id,
                           int curve_id,
                           int curve_rank,
                           std::vector<int> ordered_points,
                           const Args &args,
                           TiGER::Geometry geometry,
                           std::unordered_map<int, int> bl_point_topo,
                           const TiGER::VolumeMesh &bl_volume_mesh,
                           const std::vector<std::array<int, 3>> &global_bl_top_surface_mesh,
                           std::vector<std::array<int, 3>> &missing_candidate_triangles,
                           std::vector<std::array<int, 3>> &missing_candidate_quads,
                           std::vector<TiGER::LineMesh> &linemesh,
                           std::vector<std::vector<std::array<double, 3>>> &vir_sf_boundary_mesh,
                           std::vector<std::vector<int>> &vir_sf_boundary_mesh_id,
                           std::unordered_map<int, bool> &curve_mesh_influenced)
{
    if (args.symmetryOptimize) { // 对称面优化
        findTopLayerPoints(ordered_points,
                           bl_point_topo,
                           missing_candidate_triangles,
                           missing_candidate_quads);
    }
    // else
    // { // 对称面不优化
    //     std::unordered_map<int, vector<int>> adj_list =
    //     findBoundaryAdjacency(global_bl_top_surface_mesh); findTopLayerPoints(adj_list,
    //     bl_point_topo, ordered_points);
    // }

    std::vector<std::array<double, 3>> temp_line_coord(ordered_points.size());
    vir_sf_boundary_mesh[curve_rank].resize(
        ordered_points.size()); // 可能增加了短边，所以数组会变化
    vir_sf_boundary_mesh_id[curve_rank].resize(ordered_points.size());
    for (int k = 0; k < ordered_points.size(); k++) {
        temp_line_coord[k] = bl_volume_mesh.coords[ordered_points[k]];
        vir_sf_boundary_mesh[curve_rank][k] =
            bl_volume_mesh.coords[ordered_points[k]];               // 更新虚拟线网格coord
        vir_sf_boundary_mesh_id[curve_rank][k] = ordered_points[k]; // 更新虚拟线网格id
    }
    // TODO: delete output
    // TiGER::writeMesh(
    //     "main_line_old" + std::to_string(surface_id) + std::to_string(curve_id) + ".vtk",
    //     linemesh[curve_id]);
    TiGER::LineMesh temp_line_mesh;
    temp_line_mesh.coord = temp_line_coord;
    linemesh[curve_id] = temp_line_mesh;
    // TODO: delete output
    // TiGER::writeMesh(
    //     "main_line_new" + std::to_string(surface_id) + std::to_string(curve_id) + ".vtk",
    //     linemesh[curve_id]);

    // cut side edges
    double min_length_start = std::numeric_limits<double>::max();
    double min_length_end = std::numeric_limits<double>::max();
    std::pair<int, bool> min_length_start_id, min_length_end_id;

    double temp_u_max, temp_u_min, length_max = 1.0, length_min = 0;
    TiGER::mapNormal2Real(geometry.curves_[curve_id], temp_u_max, length_max);
    TiGER::mapNormal2Real(geometry.curves_[curve_id], temp_u_min, length_min);
    std::array<double, 3> temp_end_coord = geometry.curves_[curve_id]->d0Function(temp_u_max);
    std::array<double, 3> temp_start_coord = geometry.curves_[curve_id]->d0Function(temp_u_min);

    for (int k = 0; k < geometry.topo_surf_to_curves_[surface_id].size(); k++) {

        int cur_curve = geometry.topo_surf_to_curves_[surface_id][k];
        if (cur_curve != curve_id) {
            double cur_u_max, cur_u_min, length_max = 1.0, length_min = 0;
            TiGER::mapNormal2Real(geometry.curves_[cur_curve], cur_u_max, length_max);
            TiGER::mapNormal2Real(geometry.curves_[cur_curve], cur_u_min, length_min);
            std::array<double, 3> cur_end_coord =
                geometry.curves_[cur_curve]->d0Function(cur_u_max);
            std::array<double, 3> cur_start_coord =
                geometry.curves_[cur_curve]->d0Function(cur_u_min);
            if (vector_differ(cur_start_coord, temp_start_coord) < min_length_start) {
                min_length_start = vector_differ(cur_start_coord, temp_start_coord);
                min_length_start_id = std::make_pair(k, true);
            }
            if (vector_differ(cur_end_coord, temp_start_coord) < min_length_start) {
                min_length_start = vector_differ(cur_end_coord, temp_start_coord);
                min_length_start_id = std::make_pair(k, false);
            }
            if (vector_differ(cur_start_coord, temp_end_coord) < min_length_end) {
                min_length_end = vector_differ(cur_start_coord, temp_end_coord);
                min_length_end_id = std::make_pair(k, true);
            }
            if (vector_differ(cur_end_coord, temp_end_coord) < min_length_end) {
                min_length_end = vector_differ(cur_end_coord, temp_end_coord);
                min_length_end_id = std::make_pair(k, false);
            }
        }
    }
    if (min_length_start_id.second) {
        vir_sf_boundary_mesh[min_length_start_id.first][0] = vir_sf_boundary_mesh[curve_rank][0];
        vir_sf_boundary_mesh_id[min_length_start_id.first][0] =
            vir_sf_boundary_mesh_id[curve_rank][0];
        curve_mesh_influenced[geometry
                                  .topo_surf_to_curves_[surface_id][min_length_start_id.first]] =
            true;
    } else {
        vir_sf_boundary_mesh[min_length_start_id.first].back() =
            vir_sf_boundary_mesh[curve_rank][0];
        vir_sf_boundary_mesh_id[min_length_start_id.first].back() =
            vir_sf_boundary_mesh_id[curve_rank][0];
        curve_mesh_influenced[geometry
                                  .topo_surf_to_curves_[surface_id][min_length_start_id.first]] =
            true;
    }
    if (min_length_end_id.second) {
        vir_sf_boundary_mesh[min_length_end_id.first][0] = vir_sf_boundary_mesh[curve_rank].back();
        vir_sf_boundary_mesh_id[min_length_end_id.first][0] =
            vir_sf_boundary_mesh_id[curve_rank].back();
        curve_mesh_influenced[geometry.topo_surf_to_curves_[surface_id][min_length_end_id.first]] =
            true;
    } else {
        vir_sf_boundary_mesh[min_length_end_id.first].back() =
            vir_sf_boundary_mesh[curve_rank].back();
        vir_sf_boundary_mesh_id[min_length_end_id.first].back() =
            vir_sf_boundary_mesh_id[curve_rank].back();
        curve_mesh_influenced[geometry.topo_surf_to_curves_[surface_id][min_length_end_id.first]] =
            true;
    }
}

void regenerate_vice_curve(int curve_id,
                           const Args &args,
                           const TiGER::Geometry &geometry,
                           const TiGER::SizingFunction &size_field,
                           const std::vector<std::array<double, 3>> &vir_curve_mesh,
                           const std::vector<int> &vir_curve_mesh_id,
                           std::unordered_map<int, int> reverse_bl_point_topo,
                           const TiGER::VolumeMesh &bl_volume_mesh,
                           std::vector<TiGER::LineMesh> &linemesh,
                           std::vector<TiGER::LineMesh> &whole_linemesh)
{
    // TODO: delete output
    // TiGER::writeMesh("vice_curve_old" + std::to_string(curve_id) + ".vtk", linemesh[curve_id]);
    std::array<double, 3> startPt = vir_curve_mesh[0];
    std::array<double, 3> endPt = vir_curve_mesh.back();
    int startPt_id = vir_curve_mesh_id[0];
    int endPt_id = vir_curve_mesh_id.back();

    std::vector<std::array<double, 3>> head_points;
    std::vector<std::array<double, 3>> tail_points;
    int temp_point = startPt_id;
    while (reverse_bl_point_topo.find(temp_point) != reverse_bl_point_topo.end()) {
        temp_point = reverse_bl_point_topo[temp_point];
        head_points.push_back(bl_volume_mesh.coords[temp_point]);
    }
    std::reverse(head_points.begin(), head_points.end());
    temp_point = endPt_id;
    while (reverse_bl_point_topo.find(temp_point) != reverse_bl_point_topo.end()) {
        temp_point = reverse_bl_point_topo[temp_point];
        tail_points.push_back(bl_volume_mesh.coords[temp_point]);
    }
    double begin_para = 0.0, end_para = 0.0;
    if (head_points.size()) {
        begin_para = args.firstLayerLength * pow(args.growthRatio, head_points.size() - 1);
    }
    if (tail_points.size()) {
        end_para = args.firstLayerLength * pow(args.growthRatio, tail_points.size() - 1);
    }

    std::shared_ptr<TiGER::GeometryCurve> curves = std::make_shared<TiGER::GeometryCurve>();
    createGeometryCurve(startPt, endPt, *curves);
    std::vector<TiGER::LineMesh> segements;
    TiGER::LineMesh regenerated_curve_mesh;

    if (size_field) { // 使用尺寸场
        // TiGER::CurveParameters cp;
        // TiGER::discretize_curve::Grid1D_Legacy({ curves }, size_field, cp,
        // regenerated_curve_mesh);
        TiGER::CurveParameters args;
        TiGER::discretize_curve::PCurve_LGrid_Partial(geometry.curves_[curve_id],
                                                      startPt,
                                                      endPt,
                                                      size_field,
                                                      args,
                                                      regenerated_curve_mesh);
        regenerated_curve_mesh.coord[0] = startPt;
        regenerated_curve_mesh.coord.back() = endPt;
    } else {                        // 不使用尺寸场
        if (args.curveTransition) { // 过渡
            TiGER::CurveParametersTanh targs;
            targs.setgrid1d_begin_s(begin_para);
            targs.setgrid1d_end_s(end_para);
            targs.setgrid1d_dimension(10);
            TiGER::discretize_curve::PCurve_LGrid_Tanh({curves}, targs, segements);
        } else { // 不过渡
            TiGER::CurveParametersDimension dargs;
            dargs.setgrid1d_dimension(10);
            dargs.setgrid1d_delta_s(3);
            dargs.setgrid1d_angle(10);
            const std::vector<std::vector<std::shared_ptr<TiGER::GeometrySurface>>> surfaces;
            TiGER::discretize_curve::PCurve_LGrid_Dimension({curves}, surfaces, dargs, segements);
        }
        regenerated_curve_mesh = segements[0];
    }

    linemesh[curve_id] = regenerated_curve_mesh;
    // TODO: delete output
    // TiGER::writeMesh("vice_curve_new" + std::to_string(curve_id) + ".vtk", linemesh[curve_id]);
    std::vector<std::array<double, 3>> all_points;
    all_points.insert(all_points.end(), head_points.begin(), head_points.end());
    all_points.insert(all_points.end(),
                      regenerated_curve_mesh.coord.begin(),
                      regenerated_curve_mesh.coord.end());
    all_points.insert(all_points.end(), tail_points.begin(), tail_points.end());
    whole_linemesh[curve_id].coord = all_points;
}

int symmetryOptimize(const Args &args, MeshProp &prop, InterMediate &mediate)
{
    int status = 0;
    prop.wholeLinemesh = prop.lineMesh;
    std::vector<std::array<int, 3>> missing_candidate_triangles;
    std::vector<std::array<int, 3>> missing_candidate_quads;
    std::unordered_map<int, bool> curve_mesh_influenced;
    std::unordered_map<int, bool> curve_mesh_modified;

    TiGER::KdTreeM bl_volume_mesh_tree(3);
    for (int i = 0; i < prop.boundaryVolumeMesh.coords.size(); i++) {
        Eigen::Vector3d vec{prop.boundaryVolumeMesh.coords[i][0],
                            prop.boundaryVolumeMesh.coords[i][1],
                            prop.boundaryVolumeMesh.coords[i][2]};
        bl_volume_mesh_tree.insert3DNode(vec, i);
    }

    // 三棱柱id映射关系
    std::unordered_map<int, int> bl_point_topo;
    std::unordered_map<int, int> reverse_bl_point_topo;
    for (int i = 0; i < prop.boundaryVolumeMesh.prisms.size(); i++) {
        for (int j = 0; j < 3; j++) {
            bl_point_topo[prop.boundaryVolumeMesh.prisms[i][j]] =
                prop.boundaryVolumeMesh.prisms[i][j + 3];
            reverse_bl_point_topo[prop.boundaryVolumeMesh.prisms[i][j + 3]] =
                prop.boundaryVolumeMesh.prisms[i][j];
        }
    }

    // 记录物面边界
    std::unordered_map<int, int> bl_curve;
    for (int i = 0; i < args.wallSurface.size(); i++) {
        int temp_surface = args.wallSurface[i];
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[temp_surface].size(); j++) {
            bl_curve[prop.geometry.topo_surf_to_curves_[temp_surface][j]] = temp_surface;
        }
    }

    // 边界层体网格id映射到顶层面网格
    std::vector<std::array<int, 3>> global_bl_top_surface_mesh;
    for (int i = 0; i < prop.boundaryTopSurfaceMesh.tris.size(); i++) {
        Eigen::Vector3d p1 = {
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][0]][0],
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][0]][1],
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][0]][2]};
        Eigen::Vector3d p2 = {
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][1]][0],
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][1]][1],
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][1]][2]};
        Eigen::Vector3d p3 = {
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][2]][0],
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][2]][1],
            prop.boundaryTopSurfaceMesh.coords[prop.boundaryTopSurfaceMesh.tris[i][2]][2]};
        auto ans1 = bl_volume_mesh_tree.query3DNodeByDistance(p1, 1e-25);
        auto ans2 = bl_volume_mesh_tree.query3DNodeByDistance(p2, 1e-25);
        auto ans3 = bl_volume_mesh_tree.query3DNodeByDistance(p3, 1e-25);
        std::array<int, 3> temp{ans1[0], ans2[0], ans3[0]};
        global_bl_top_surface_mesh.push_back(temp);
    };

    TiGER::IsotropicSurfaceParametersTri args_surfacemesh;

    // 重构源面网格
    for (int i = 0; i < args.sourceSurface.size(); i++) {
        int symm_surface = args.sourceSurface[i];

        // 建立虚拟网格
        std::vector<std::vector<std::array<double, 3>>> vir_sf_boundary_mesh(
            prop.geometry.topo_surf_to_curves_[symm_surface].size());
        std::vector<std::vector<int>> vir_sf_boundary_mesh_id(
            prop.geometry.topo_surf_to_curves_[symm_surface].size());
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int temp_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            vir_sf_boundary_mesh[j] = prop.lineMesh[temp_curve].coord;
            vir_sf_boundary_mesh_id[j].resize(prop.lineMesh[temp_curve].coord.size());
        }

        // 重生成主边界线网格
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int wall_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            if (bl_curve.find(wall_curve) != bl_curve.end())    // 判断是否为主边界线
            {
                std::vector<Eigen::Vector3d> wall_curve_points; // 主边界线坐标
                for (int i = 0; i < prop.lineMesh[wall_curve].coord.size(); i++) {
                    Eigen::Vector3d temp(prop.lineMesh[wall_curve].coord[i][0],
                                         prop.lineMesh[wall_curve].coord[i][1],
                                         prop.lineMesh[wall_curve].coord[i][2]);
                    wall_curve_points.push_back(temp);
                }
                std::vector<int> wall_curve_id(wall_curve_points.size()); // 主边界线id
                for (int i = 0; i < wall_curve_points.size(); i++) {
                    Eigen::Vector3d vec = wall_curve_points[i];
                    double eps = 1e-25;
                    auto ans = bl_volume_mesh_tree.query3DNodeByDistance(vec, eps);
                    while (ans.empty()) {
                        eps *= 2;
                        ans = bl_volume_mesh_tree.query3DNodeByDistance(vec, eps);
                    }
                    wall_curve_id[i] = ans[0];
                }

                regenerate_main_curve(symm_surface,
                                      wall_curve,
                                      j,
                                      wall_curve_id,
                                      args,
                                      prop.geometry,
                                      bl_point_topo,
                                      prop.boundaryVolumeMesh,
                                      global_bl_top_surface_mesh,
                                      missing_candidate_triangles,
                                      missing_candidate_quads,
                                      prop.lineMesh,
                                      vir_sf_boundary_mesh,
                                      vir_sf_boundary_mesh_id,
                                      curve_mesh_influenced);
            }
        }

        // 重生成副边界线网格
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int temp_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            if (bl_curve.find(temp_curve) == bl_curve.end() && curve_mesh_influenced[temp_curve] &&
                !curve_mesh_modified[temp_curve]) { // 网格线被影响但尚未改变的副边界线
                regenerate_vice_curve(temp_curve,
                                      args,
                                      prop.geometry,
                                      prop.sizeField,
                                      vir_sf_boundary_mesh[j],
                                      vir_sf_boundary_mesh_id[j],
                                      reverse_bl_point_topo,
                                      prop.boundaryVolumeMesh,
                                      prop.lineMesh,
                                      prop.wholeLinemesh);

                // 将副边界网格投影到目标面
                int target_curve = mediate.periodicCurve[temp_curve];
                TiGER::LineMesh target_curve_mesh;
                for (int k = 0; k < prop.lineMesh[temp_curve].coord.size(); k++) {
                    std::array<double, 3> temp_coord =
                        mat_multiply_vec(mediate.rotation, prop.lineMesh[temp_curve].coord[k]);
                    for (int l = 0; l < 3; l++) {
                        temp_coord[l] += mediate.translation[l];
                    }
                    target_curve_mesh.coord.push_back(temp_coord);
                }
                prop.lineMesh[target_curve] = target_curve_mesh;
                curve_mesh_modified[temp_curve] = true;
                curve_mesh_modified[target_curve] = true;
            }
        }

        // 生成源面面网格
        std::vector<TiGER::LineMesh> surface_boundary;
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            surface_boundary.emplace_back(
                prop.lineMesh[prop.geometry.topo_surf_to_curves_[symm_surface][j]]);
        }
        TiGER::discretize_surface::PSurf_TGrid_AFT(prop.geometry.surfaces_[symm_surface],
                                                   surface_boundary,
                                                   args_surfacemesh,
                                                   prop.sizeField,
                                                   prop.localSurfaceMesh[symm_surface]);
        // TiGER::MESHIO::writeMesh("renew_surface"+to_string(symm_surface)+".vtk",
        // local_surface_mesh[symm_surface]);

        // 将源面面网格投影到目标面
        int temp_target_mesh = mediate.periodicSurface[symm_surface];
        std::vector<std::array<double, 3>> target_mesh_coord;
        prop.localSurfaceMesh[temp_target_mesh].coords.clear();
        for (int j = 0; j < prop.localSurfaceMesh[symm_surface].coords.size(); j++) {
            std::array<double, 3> temp_coord =
                mat_multiply_vec(mediate.rotation, prop.localSurfaceMesh[symm_surface].coords[j]);
            for (int l = 0; l < 3; l++) {
                temp_coord[l] += mediate.translation[l];
            }
            target_mesh_coord.push_back(temp_coord);
        }
        prop.localSurfaceMesh[temp_target_mesh].coords = target_mesh_coord;
        prop.localSurfaceMesh[temp_target_mesh].tris = prop.localSurfaceMesh[symm_surface].tris;
        // TiGER::MESHIO::writeMesh("renew_surface"+to_string(temp_target_mesh)+".vtk",
        // local_surface_mesh[temp_target_mesh]);
    }

    // 重构目标面主边界线网格
    for (int i = 0; i < args.targetSurface.size(); i++) {
        int symm_surface = args.targetSurface[i];

        // 建立虚拟网格
        std::vector<std::vector<std::array<double, 3>>> vir_sf_boundary_mesh(
            prop.geometry.topo_surf_to_curves_[symm_surface].size());
        std::vector<std::vector<int>> vir_sf_boundary_mesh_id(
            prop.geometry.topo_surf_to_curves_[symm_surface].size());
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int temp_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            vir_sf_boundary_mesh[j] = prop.lineMesh[temp_curve].coord;
            vir_sf_boundary_mesh_id[j].resize(prop.lineMesh[temp_curve].coord.size());
        }

        // 重生成主边界线网格
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int wall_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            if (bl_curve.find(wall_curve) != bl_curve.end())    // 判断是否为主边界线
            {
                std::vector<Eigen::Vector3d> wall_curve_points; // 主边界线坐标
                for (int i = 0; i < prop.lineMesh[wall_curve].coord.size(); i++) {
                    Eigen::Vector3d temp(prop.lineMesh[wall_curve].coord[i][0],
                                         prop.lineMesh[wall_curve].coord[i][1],
                                         prop.lineMesh[wall_curve].coord[i][2]);
                    wall_curve_points.push_back(temp);
                }
                std::vector<int> wall_curve_id(wall_curve_points.size()); // 主边界线id
                for (int i = 0; i < wall_curve_points.size(); i++) {
                    Eigen::Vector3d vec = wall_curve_points[i];
                    double eps = 1e-25;
                    auto ans = bl_volume_mesh_tree.query3DNodeByDistance(vec, eps);
                    while (ans.empty()) {
                        eps *= 2;
                        ans = bl_volume_mesh_tree.query3DNodeByDistance(vec, eps);
                    }
                    wall_curve_id[i] = ans[0];
                }

                regenerate_main_curve(symm_surface,
                                      wall_curve,
                                      j,
                                      wall_curve_id,
                                      args,
                                      prop.geometry,
                                      bl_point_topo,
                                      prop.boundaryVolumeMesh,
                                      global_bl_top_surface_mesh,
                                      missing_candidate_triangles,
                                      missing_candidate_quads,
                                      prop.lineMesh,
                                      vir_sf_boundary_mesh,
                                      vir_sf_boundary_mesh_id,
                                      curve_mesh_influenced);
            }
        }
    }

    // 重构非周期面网格
    for (int i = 0; i < args.symmetrySurface.size(); i++) {
        int symm_surface = args.symmetrySurface[i];

        // 建立虚拟网格
        std::vector<std::vector<std::array<double, 3>>> vir_sf_boundary_mesh(
            prop.geometry.topo_surf_to_curves_[symm_surface].size());
        std::vector<std::vector<int>> vir_sf_boundary_mesh_id(
            prop.geometry.topo_surf_to_curves_[symm_surface].size());
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int temp_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            vir_sf_boundary_mesh[j] = prop.lineMesh[temp_curve].coord;
            vir_sf_boundary_mesh_id[j].resize(prop.lineMesh[temp_curve].coord.size());
        }

        // 重生成主边界线网格
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int wall_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            if (bl_curve.find(wall_curve) != bl_curve.end())    // 判断是否为主边界线
            {
                std::vector<Eigen::Vector3d> wall_curve_points; // 主边界线坐标
                for (int i = 0; i < prop.lineMesh[wall_curve].coord.size(); i++) {
                    Eigen::Vector3d temp(prop.lineMesh[wall_curve].coord[i][0],
                                         prop.lineMesh[wall_curve].coord[i][1],
                                         prop.lineMesh[wall_curve].coord[i][2]);
                    wall_curve_points.push_back(temp);
                }
                std::vector<int> wall_curve_id(wall_curve_points.size()); // 主边界线id
                for (int i = 0; i < wall_curve_points.size(); i++) {
                    Eigen::Vector3d vec = wall_curve_points[i];
                    double eps = 1e-25;
                    auto ans = bl_volume_mesh_tree.query3DNodeByDistance(vec, eps);
                    while (ans.empty()) {
                        eps *= 2;
                        ans = bl_volume_mesh_tree.query3DNodeByDistance(vec, eps);
                    }
                    wall_curve_id[i] = ans[0];
                }

                regenerate_main_curve(symm_surface,
                                      wall_curve,
                                      j,
                                      wall_curve_id,
                                      args,
                                      prop.geometry,
                                      bl_point_topo,
                                      prop.boundaryVolumeMesh,
                                      global_bl_top_surface_mesh,
                                      missing_candidate_triangles,
                                      missing_candidate_quads,
                                      prop.lineMesh,
                                      vir_sf_boundary_mesh,
                                      vir_sf_boundary_mesh_id,
                                      curve_mesh_influenced);
            }
        }

        // 重生成副边界线网格
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            int temp_curve = prop.geometry.topo_surf_to_curves_[symm_surface][j];
            if (bl_curve.find(temp_curve) == bl_curve.end() && curve_mesh_influenced[temp_curve] &&
                !curve_mesh_modified[temp_curve]) {
                regenerate_vice_curve(temp_curve,
                                      args,
                                      prop.geometry,
                                      prop.sizeField,
                                      vir_sf_boundary_mesh[j],
                                      vir_sf_boundary_mesh_id[j],
                                      reverse_bl_point_topo,
                                      prop.boundaryVolumeMesh,
                                      prop.lineMesh,
                                      prop.wholeLinemesh);
                curve_mesh_modified[temp_curve] = true;
            }
        }

        // 重生成面网格
        std::vector<TiGER::LineMesh> surface_boundary;
        for (int j = 0; j < prop.geometry.topo_surf_to_curves_[symm_surface].size(); j++) {
            surface_boundary.emplace_back(
                prop.lineMesh[prop.geometry.topo_surf_to_curves_[symm_surface][j]]);
        }
        TiGER::discretize_surface::PSurf_TGrid_AFT(prop.geometry.surfaces_[symm_surface],
                                                   surface_boundary,
                                                   args_surfacemesh,
                                                   prop.sizeField,
                                                   prop.localSurfaceMesh[symm_surface]);
        // TiGER::MESHIO::writeMesh("renew_surface"+to_string(symm_surface)+".vtk",
        // local_surface_mesh[symm_surface]);
    }

    if (args.symmetryOptimize) {
        std::vector<Eigen::Vector3d> toplayer_point_list;
        std::vector<int> toplayer_global_idx(
            prop.boundaryTopSurfaceMesh.coords
                .size()); // pnSN0:附面层顶层节点个数;ppdSNC0：附面层顶层节点坐标
        for (int k = 0; k < prop.boundaryTopSurfaceMesh.coords.size(); k++) {
            toplayer_point_list.push_back({prop.boundaryTopSurfaceMesh.coords[k][0],
                                           prop.boundaryTopSurfaceMesh.coords[k][1],
                                           prop.boundaryTopSurfaceMesh.coords[k][2]});
        }
        std::set<int> toplayer_points_set; // check a point in toplayer
        TiGER::KdTreeM toplayer_tree(3);
        for (int i = 0; i < prop.boundaryVolumeMesh.coords.size(); i++) { // 附面层所有节点坐标
            Eigen::Vector3d vec{prop.boundaryVolumeMesh.coords[i][0],
                                prop.boundaryVolumeMesh.coords[i][1],
                                prop.boundaryVolumeMesh.coords[i][2]};
            toplayer_tree.insert3DNode(vec, i);
        }
        for (int i = 0; i < toplayer_point_list.size(); i++) {
            Eigen::Vector3d vec = toplayer_point_list[i];
            auto ans = toplayer_tree.query3DNodeByDistance(vec, 1e-25);
            toplayer_global_idx[i] = ans[0];
            toplayer_points_set.insert(toplayer_global_idx[i]);
        }
        std::vector<std::array<int, 3>> toplayer_global_tris;
        for (int k = 0; k < prop.boundaryTopSurfaceMesh.tris.size(); k++) {
            toplayer_global_tris.push_back(
                {toplayer_global_idx[prop.boundaryTopSurfaceMesh.tris[k][0]],
                 toplayer_global_idx[prop.boundaryTopSurfaceMesh.tris[k][1]],
                 toplayer_global_idx[prop.boundaryTopSurfaceMesh.tris[k][2]]});
        }
        std::vector<std::array<int, 3>> missTri;
        for (auto i : missing_candidate_triangles) {
            if (toplayer_points_set.find(i[2]) != toplayer_points_set.end()) {
                missTri.push_back(i);
            }
        }
        // for (int k = 0; k < missing_candidate_quads.size(); k++) {
        //     int lower1 = missing_candidate_quads[k][1];
        //     int lower2 = missing_candidate_quads[k][2];
        //     if (toplayer_points_set.find(lower1) != toplayer_points_set.end() &&
        //         toplayer_points_set.find(lower2) != toplayer_points_set.end()) {
        //         missTri.push_back({ missing_candidate_quads[k][0], missing_candidate_quads[k][1],
        //         missing_candidate_quads[k][2] }); missTri.push_back({
        //         missing_candidate_quads[k][1], missing_candidate_quads[k][2],
        //         missing_candidate_quads[k][3] });
        //     }
        // }
        prop.symmetryMissingMesh.coords = prop.boundaryVolumeMesh.coords;
        prop.symmetryMissingMesh.tris = missTri;
    }

    return 0;
}

void remove_unused_vertices(std::vector<std::array<double, 3>> &coords,
                            std::vector<std::array<int, 3>> &tris)
{
    // 收集所有被拓扑使用的顶点索引
    std::unordered_set<int> used_indices;
    for (const auto &tri : tris) {
        used_indices.insert(tri[0]);
        used_indices.insert(tri[1]);
        used_indices.insert(tri[2]);
    }

    // 创建新旧索引映射
    std::vector<int> new_indices(coords.size(), -1);
    int new_index = 0;
    for (int i = 0; i < coords.size(); ++i) {
        if (used_indices.count(i)) {
            new_indices[i] = new_index++;
        }
    }

    // 移除未使用的顶点
    std::vector<std::array<double, 3>> new_coords;
    new_coords.reserve(used_indices.size());
    for (int i = 0; i < coords.size(); ++i) {
        if (used_indices.count(i)) {
            new_coords.push_back(coords[i]);
        }
    }

    // 更新拓扑中的索引
    for (auto &tri : tris) {
        tri[0] = new_indices[tri[0]];
        tri[1] = new_indices[tri[1]];
        tri[2] = new_indices[tri[2]];
    }

    // 替换原始坐标
    coords = std::move(new_coords);
}

int generateVolumeMesh(const Args &args, MeshProp &prop, InterMediate &mediate, MeshParam &param)
{
    int status = 0;
    for (int i = 0; i < args.symmetrySurface.size(); i++) {
        int temp_surface = args.symmetrySurface[i];
        prop.surfaceMeshForTetLocal.push_back(prop.localSurfaceMesh[temp_surface]);
    }
    for (int i = 0; i < args.sourceSurface.size(); i++) {
        int source_surface = args.sourceSurface[i];
        int target_surface = mediate.periodicSurface[source_surface];
        prop.surfaceMeshForTetLocal.push_back(prop.localSurfaceMesh[source_surface]);
        prop.surfaceMeshForTetLocal.push_back(prop.localSurfaceMesh[target_surface]);
    }
    prop.surfaceMeshForTetLocal.push_back(prop.boundaryTopSurfaceMesh);
    if (args.symmetryOptimize) {
        prop.surfaceMeshForTetLocal.push_back(prop.symmetryMissingMesh);
        // TiGER::MESHIO::writeMesh("symmetry_missing_mesh.vtk", symmetry_missing_mesh);
    }

    TiGER::mergeMesh(prop.surfaceMeshForTetLocal, prop.globalTetSurface);
    remove_unused_vertices(prop.globalTetSurface.coords, prop.globalTetSurface.tris);
    // TiGER::MESHIO::writeMesh("surface_mesh_for_tet.vtk", surface_mesh_for_tetra_global);
    prop.globalTetSurface.attribute_cell_int.resize(prop.globalTetSurface.tris.size() +
                                                    prop.globalTetSurface.quads.size());
    prop.globalTetSurface.attribute_cell_normal.resize(prop.globalTetSurface.tris.size() +
                                                       prop.globalTetSurface.quads.size());
    prop.globalTetSurface.attribute_point_normal.resize(prop.globalTetSurface.tris.size() +
                                                        prop.globalTetSurface.quads.size());
    TiGER::writeMesh("surface_for_tet.vtk", prop.globalTetSurface);

    TiGER::tetrahedral_mesh::TetGrid_DT(prop.globalTetSurface,
                                                 param.tetArgs,
                                                 prop.tetVolumeMesh,
                                                 nullptr);

    // 输出边界层网格用于检查
    std::cout << "[INFO] Writing boundary layer mesh...\n";
    TiGER::writeMesh("boundary_volume_mesh.vtk", prop.boundaryVolumeMesh);
    std::cout << "  - Prisms: " << prop.boundaryVolumeMesh.prisms.size() << "\n";
    std::cout << "  - Nodes: " << prop.boundaryVolumeMesh.coords.size() << "\n";
    
    // 输出四面体网格用于检查
    std::cout << "[INFO] Writing tetrahedral mesh...\n";
    TiGER::writeMesh("tet_volume_mesh.vtk", prop.tetVolumeMesh);
    std::cout << "  - Tetras: " << prop.tetVolumeMesh.tetras.size() << "\n";
    std::cout << "  - Nodes: " << prop.tetVolumeMesh.coords.size() << "\n";
    
    // 合并体网格
    std::vector<TiGER::VolumeMesh> volume_local;
    volume_local.push_back(prop.boundaryVolumeMesh);
    volume_local.push_back(prop.tetVolumeMesh);
    std::cout << "[INFO] Merging volume meshes...\n";
    TiGER::mergeMesh(volume_local, prop.globalVolumeMesh);
    std::cout << "[DONE] Volume mesh merged successfully\n";
    
    // 输出合并后的完整体网格
    TiGER::writeMesh("global_volume_mesh.vtk", prop.globalVolumeMesh);
    
    /*------------------------------网格统计信息-----------------------------*/
    std::cout << "\n[MESH STATISTICS]\n";
    std::cout << "==========================================\n";
    std::cout << "Tetrahedra:  " << prop.globalVolumeMesh.tetras.size() << "\n";
    std::cout << "Pyramids:    " << prop.globalVolumeMesh.pyramids.size() << "\n";
    std::cout << "Prisms:      " << prop.globalVolumeMesh.prisms.size() << "\n";
    std::cout << "Hexahedra:   " << prop.globalVolumeMesh.hexs.size() << "\n";
    std::cout << "Total Nodes: " << prop.globalVolumeMesh.coords.size() << "\n";
    int total_elements = prop.globalVolumeMesh.tetras.size() + 
                        prop.globalVolumeMesh.pyramids.size() + 
                        prop.globalVolumeMesh.prisms.size() + 
                        prop.globalVolumeMesh.hexs.size();
    std::cout << "Total Elements: " << total_elements << "\n";
    std::cout << "==========================================\n\n";
    
    // 提取表面网格
    std::cout << "[INFO] Extracting surface mesh from volume...\n";
    TiGER::extractSurfaceMesh(prop.globalVolumeMesh, prop.surfaceFromVolume);
    std::cout << "[DONE] Surface extracted: " << prop.surfaceFromVolume.tris.size() 
              << " triangles\n";
    
    // 标记表面网格
    std::cout << "[INFO] Marking surface mesh with boundary conditions...\n";
    TiGER::markSurfaceMesh(prop.globalSurfaceMesh, prop.surfaceFromVolume);
    std::cout << "[DONE] Surface marked\n";
    
    // 输出最终表面网格
    TiGER::writeMesh("final_surface_mesh.vtk", prop.surfaceFromVolume);
    
    // 输出对称面缺失网格（如果存在）
    if (args.symmetryOptimize && prop.symmetryMissingMesh.tris.size() > 0) {
        std::cout << "[INFO] Writing symmetry missing mesh...\n";
        TiGER::writeMesh("symmetry_missing_mesh.vtk", prop.symmetryMissingMesh);
        std::cout << "  - Missing triangles: " << prop.symmetryMissingMesh.tris.size() << "\n";
    }
    return status;
}

int outputMesh(const Args &args, const InterMediate &mediate, MeshProp &prop)
{
    int status = 0;

    // set default name
    std::unordered_map<int, bool> hasbcName;
    for (const auto &iter : args.nameInflect) {
        hasbcName[iter.first] = true;
    }

    for (int surfaceId = 0; surfaceId < prop.geometry.surfaces_.size(); ++surfaceId) {
        if (hasbcName[surfaceId]) {
            continue;
        }
        prop.surfaceFromVolume.bc.add_entity_to_boundary(surfaceId,
                                                         TiGER::BoundaryCondition::Wall,
                                                         "default");
    }

    for (const auto &iter : args.nameInflect) {
        int surfaceid = iter.first;
        auto &bcname = iter.second;

        TiGER::BoundaryCondition bctype = TiGER::BoundaryCondition::Wall;
        auto resultP1 = std::find(args.sourceSurface.begin(), args.sourceSurface.end(), surfaceid);
        auto resultP2 = std::find(args.targetSurface.begin(), args.targetSurface.end(), surfaceid);
        auto resultSym =
            std::find(args.symmetrySurface.begin(), args.symmetrySurface.end(), surfaceid);
        auto resultWall = std::find(args.wallSurface.begin(), args.wallSurface.end(), surfaceid);

        if (resultP1 != args.sourceSurface.end()) {
            bctype = TiGER::BoundaryCondition::Symmetry;
        } else if (resultP2 != args.targetSurface.end()) {
            bctype = TiGER::BoundaryCondition::Symmetry;
        } else if (resultSym != args.symmetrySurface.end()) {
            bctype = TiGER::BoundaryCondition::Symmetry;
        } else if (resultWall != args.wallSurface.end()) {
            bctype = TiGER::BoundaryCondition::Wall;
        } else {
            bctype = TiGER::BoundaryCondition::Wall;
        }
        prop.surfaceFromVolume.bc.add_entity_to_boundary(surfaceid, bctype, bcname);
    }

    writeCGNS(mediate.outputPath, prop.surfaceFromVolume, prop.globalVolumeMesh);
    return status;
}
} // namespace turbo
