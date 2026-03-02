#pragma optimize("", off)
#pragma once

#define _CRT_SECURE_NO_WARNINGS
#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "cgns_io.h"
#include "tiger.h"
#include "tools.h"
#include <array>
#include <iostream>
#include <vector>

#include <unordered_set>

#include "merge_mesh.h"


/**
 * @brief 边界条件 (Boundary Condition) 定义
 */
struct BC {
    std::string name;             // 边界名称 (例如 "Inlet", "Wing")
    std::string type;             // 边界类型 (例如 "WALL", "SYMM", "FAR_FIELD")
    std::vector<int> faceIDs;     // 属于该边界条件的几何面 ID 列表
};

/**
 * @brief 边界条件汇总信息
 */
struct BCInfo {
    int numOfFaces;               // 几何模型中的总面数
    std::vector<BC> vecBC;        // 所有的边界条件定义集合
};

/**
 * @brief 计算域包围盒 (Bounding Box) 参数
 */
struct Box {
    std::array<double, 3> ref_coord; // 包围盒的中心参考坐标 [x, y, z]
    double ref_objLen = 0;           // 参考特征长度（通常基于物体的包围盒对角线或边长）
    double scaleX = 1.0;             // X 方向相对于 ref_objLen 的缩放比例
    double scaleY = 1.0;             // Y 方向相对于 ref_objLen 的缩放比例
    double scaleZ = 1.0;             // Z 方向相对于 ref_objLen 的缩放比例
};

/**
 * @brief 存储从配置文件加载的所有网格设置参数
 */
struct Args {
    std::string filename;                        // 几何文件路径（通常是 .stp 或 .step 文件）
    Box box;                                     // 计算域（外流场包围盒）的定义，包括中心点、缩放比例等
    TiGER::BackGroundParameters bgArgs;          // 尺寸场（背景网格）全局参数：如最大网格尺寸 hmax、最小尺寸 hmin、曲率敏感度 beta 等
    std::vector<double> surfaceFieldSize;        // 局部面尺寸控制：存储每个几何面（Face）被指定的特定网格大小
    std::vector<double> curveFieldSize;          // 局部线尺寸控制：存储每条几何线（Curve）被指定的特定网格大小
    BCInfo bcInfo;                               // 边界条件信息：包括各边界的名称、类型（如 WALL, SYMM）及关联的面 ID
    TiGER::BoundaryLayerParameters bdryArgs;     // 边界层（棱柱层）参数：首层高度、层数、增长率等
    TiGER::TetrahedraParameters tetArgs;         // 四面体体网格参数：优化等级、网格质量控制等
};

static void loadParametersFromTxt(const std::string &filepath, Args &args)
{
    std::ifstream file(filepath);
    if (!file.is_open()) {
        std::cerr << "Cannot open file for reading: " << filepath << std::endl;
        return;
    }

    std::string line;

    // 读取文件变量名
    std::getline(file, line);
    if (line.rfind("FileName=", 0) == 0) {
        std::string geoName = line.substr(9);
        while (!geoName.empty() && (geoName.back() == '\r' || geoName.back() == '\n')) {
            geoName.pop_back();
        }
        args.filename = geoName;
    }
    args.bdryArgs.setvgrid_output_io(true);
    args.tetArgs.setlayer({2, 3, 4, 5, 6, 7, 8});
    args.tetArgs.setoptlevel(1);

    // 读取基本参数
    while (std::getline(file, line)) {
        if (line.rfind("globalhMax=", 0) == 0) {
            args.bgArgs.setsizef_hmax(std::stod(line.substr(11)));
        } else if (line.rfind("globalhMin=", 0) == 0) {
            args.bgArgs.setsizef_hmin(std::stod(line.substr(11)));
        } else if (line.rfind("globalProximity=", 0) == 0) {
            args.bgArgs.setsizef_proximity(std::stod(line.substr(16)));
        } else if (line.rfind("globalTheta=", 0) == 0) {
            args.bgArgs.setsizef_theta(std::stod(line.substr(12)));
        } else if (line.rfind("globalBeta=", 0) == 0) {
            args.bgArgs.setsizef_beta(std::stod(line.substr(11)));
        } else if (line.rfind("globalStepLength=", 0) == 0) {
            args.bdryArgs.setvgrid_step_length(std::stod(line.substr(18)));
        } else if (line.rfind("globalNumOfLayers=", 0) == 0) {
            args.bdryArgs.setvgrid_number_of_layer(std::stoi(line.substr(18)));
        } else if (line.rfind("globalRatio=", 0) == 0) {
            args.bdryArgs.setvgrid_ratio(std::stod(line.substr(12)));
        }

        // 处理包围盒信息
        else if (line.rfind("BoundingBox", 0) == 0) {
            std::getline(file, line);
            if (line.rfind("coords=", 0) == 0) {
                std::istringstream coords(line.substr(7));
                double ref_coords[3];
                for (int i = 0; i < 3; ++i) {
                    std::string value;
                    std::getline(coords, value, ',');
                    ref_coords[i] = std::stod(value);
                }
                args.box.ref_coord = {ref_coords[0], ref_coords[1], ref_coords[2]};
            }
            std::getline(file, line);
            if (line.rfind("Length=", 0) == 0) {
                double length = std::stod(line.substr(7));
                // 设置到 Box 结构
                args.box.ref_objLen = length;
            }
            std::getline(file, line);
            if (line.rfind("ScaleX=", 0) == 0) {
                double scaleX = std::stod(line.substr(7));
                // 设置 scaleX
                args.box.scaleX = scaleX;
            }
            std::getline(file, line);
            if (line.rfind("ScaleY=", 0) == 0) {
                double scaleY = std::stod(line.substr(7));
                // 设置 scaleY
                args.box.scaleY = scaleY;
            }
            std::getline(file, line);
            if (line.rfind("ScaleZ=", 0) == 0) {
                double scaleZ = std::stod(line.substr(7));
                // 设置 scaleZ
                args.box.scaleZ = scaleZ;
            }
        }

        // 读取面信息
        else if (line.rfind("Face", 0) == 0) {
            std::getline(file, line);
            if (line.rfind("facenum=", 0) == 0) {
                int facenum = std::stoi(line.substr(8));
                args.bcInfo.numOfFaces = facenum;
                args.surfaceFieldSize.resize(facenum);
            }
            std::getline(file, line);
            int bcCount = std::stoi(line);
            for (int i = 0; i < bcCount; ++i) {
                std::getline(file, line);
                std::istringstream ss(line);
                BC bc;
                std::getline(ss, bc.name, '=');
                std::getline(ss, bc.type, '=');
                int faceCount;
                ss >> faceCount;
                bc.faceIDs.resize(faceCount);
                for (int j = 0; j < faceCount; ++j) {
                    std::getline(file, line);
                    std::istringstream faceStream(line);
                    int faceID;
                    double size;
                    std::string tmp;
                    std::getline(faceStream, tmp, '=');
                    faceID = std::stoi(tmp);
                    std::getline(faceStream, tmp);
                    size = std::stod(tmp);
                    args.surfaceFieldSize[faceID - 1] = size;
                    bc.faceIDs[j] = faceID - 1;
                }
                args.bcInfo.vecBC.push_back(bc);
            }
        }

        // 读取线信息
        else if (line.rfind("Curve", 0) == 0) {
            std::getline(file, line);
            int curveCount = std::stoi(line);
            args.curveFieldSize.resize(curveCount);
            for (int i = 0; i < curveCount; ++i) {
                std::getline(file, line);
                args.curveFieldSize[i] = std::stod(line);
            }
        }
    }

    file.close();
    std::cout << "Parameters have been loaded from: " << filepath << std::endl;
}

static bool areAlmostEqual(double a, double b, double epsilon = 1e-9)
{
    return std::fabs(a - b) < epsilon;
}

// static const std::string cfgpath = "aerodynamic/box/config.txt";
// static const std::string cfgpath = "aerodynamic/A320/config.txt";
// static const std::string cfgpath = "C:/Users/1111/OneDrive/Desktop/test/22/rocket_cf_config.txt";
static const std::string cfgpath = "aerodynamic/f6/configure.txt";

/**
 * @brief 外流场（Aerodynamic）网格生成案例
 * 
 * 流程概览：
 * 1. 加载配置参数 (configure.txt)
 * 2. 读取几何模型 (STEP) 并创建计算域包围盒
 * 3. 几何离散化生成 STL 背景网格
 * 4. 初始化尺寸场 (Sizing Field)
 * 5. 生成表面网格 (曲线离散化 -> 表面离散化 AFT)
 * 6. 表面网格修复与方向重置
 * 7. 设置边界条件 (BC)
 * 8. 生成棱柱边界层网格 (ALM)
 * 9. 生成四面体体网格 (Delaunay)
 * 10. 合并网格并输出 CGNS
 */
TEST_CASE("test_aerodynamic", "[test0]")
{
    // ========================================================================
    // 1. 参数加载与初始化
    // ========================================================================
    Args args;

    std::string config_filename = "../models/" + cfgpath;
    loadParametersFromTxt(config_filename, args);
    std::string dirName, fileName, baseName, extension;
    TiGER::pathInfo(config_filename, dirName, baseName, extension, fileName);

    // ========================================================================
    // 2. 几何模型读取与预处理
    // ========================================================================
    TiGER::Geometry geometry_nobbox;
    TiGER::readModelParameters args_geometry;

    size_t pos = cfgpath.find_last_of("/\\");
    std::string relativepath = (pos == std::string::npos) ? "" : cfgpath.substr(0, pos + 1);
    TiGER::readModelParameters readmodel_args;
    std::string stp_path = dirName + "/" + args.filename;
    
    // 读取 STEP 格式几何文件
    TiGER::readGeometry(stp_path, geometry_nobbox, readmodel_args);
    TiGER::pathInfo(stp_path, dirName, baseName, extension, fileName);

    // ========================================================================
    // 3. 计算域设置 (包围盒)
    // ========================================================================
    std::array<double, 3> center = args.box.ref_coord;
    std::array<double, 3> dimention;
    dimention.fill(args.box.ref_objLen);

    dimention[0] = args.box.ref_objLen * args.box.scaleX;
    dimention[1] = args.box.ref_objLen * args.box.scaleY;
    dimention[2] = args.box.ref_objLen * args.box.scaleZ;

    // 创建包围盒并与原几何合并
    TiGER::Geometry bbox = TiGER::createBox(center, dimention);
    TiGER::Geometry geometry = TiGER::mergeGeometries(geometry_nobbox, bbox);

    // ========================================================================
    // 4. 背景网格离散化 (STL生成)
    // ========================================================================
    TiGER::generateStlParameters args_stl;
    TiGER::SurfaceMesh stl;
    TiGER::SurfaceMesh tempStl;
    
    // 将几何离散化为三角形网格 (STL)，用于后续尺寸场计算的背景支持
    TiGER::tessellateGeometry(geometry_nobbox, tempStl, args_stl);
    TiGER::tessellateGeometry(geometry, stl, args_stl);

    std::cout << "\n========== STAGE 1: STL Tessellation ==========" << std::endl;
    std::cout << "Geometry STL triangles: " << tempStl.tris.size() << std::endl;
    std::cout << "Total STL (with bbox) triangles: " << stl.tris.size() << std::endl;
    std::cout << "Total STL nodes: " << stl.coords.size() << std::endl;
    TiGER::writeMesh("output_stage1_geometry_stl.vtk", tempStl);
    TiGER::writeMesh("output_stage1_total_stl.vtk", stl);
    std::cout << "Output: output_stage1_geometry_stl.vtk, output_stage1_total_stl.vtk" << std::endl;
    std::cout << "===============================================\n" << std::endl;

    // ========================================================================
    // 5. 尺寸场初始化 (Sizing Field)
    // ========================================================================
    TiGER::SizingManager sizingmanager;
    std::cout << stl.point_attribute_double.size() << std::endl;
    std::cout << stl.coords.size() << std::endl;
    std::cout << stl.tris.size() << std::endl;
    std::cout << stl.regions.size() << std::endl;
    args.bgArgs.setsizef_backgrondmesh(tempStl);
    
    // 初始化背景网格对象，用于后续查询空间各点的期望网格尺寸
    auto bkgmPointer = TiGER::SizingFunc::initBackGroundMeshObject(args.bgArgs);
    TiGER::SizingFunc::addSizingHandler(bkgmPointer, sizingmanager);
    
    std::cout << "\n========== STAGE 2: Sizing Field Initialization ==========" << std::endl;
    auto bgMesh = TiGER::SizingFunc::exportBackgroundMesh(bkgmPointer);
    std::cout << "Background mesh nodes: " << bgMesh.coords.size() << std::endl;
    std::cout << "Background mesh size attributes: " << bgMesh.point_attribute_double.size() << std::endl;
    TiGER::writeMesh("output_stage2_background_mesh.vtk", bgMesh);
    std::cout << "Output: output_stage2_background_mesh.vtk" << std::endl;
    std::cout << "==========================================================\n" << std::endl;
    
    // ========================================================================
    // 6. 表面网格生成流程
    // ========================================================================
    std::cout << "----- Begin Generate SurfaceMesh -----" << std::endl;

    // 定义尺寸查询函数
    TiGER::SizingFunction size_field = [&](const double& x, const double& y, const double& z) {
        return bkgmPointer->getsize(x, y, z);
        };

    // 解析需要局部加密的面和线
    // 逻辑：遍历每个实体的尺寸设置，如果设定的尺寸不等同于全局最大尺寸(hmax)，说明该实体需要特殊/更细的网格
    std::map<double, std::vector<int>> surfaceIndex; // 存储结构: {目标尺寸 -> [面ID列表]}
    std::map<double, std::vector<int>> curveIndex;   // 存储结构: {目标尺寸 -> [线ID列表]}
    
    // args.surfaceFieldSize 在 loadParametersFromTxt 中解析 "Face" 块时被填充
    // 默认情况下，如果不指定，通常会被设为 hmax。如果用户在配置里特意写了 "faceID=X, size=0.5"，这里就会捕捉到
    for (int i = 0; i < args.surfaceFieldSize.size(); ++i) {
        double value = args.surfaceFieldSize[i];
        // 如果该面的指定尺寸 != 全局默认最大尺寸，则认为这是一个“特征面”，需要记录下来用于后续的局部加密处理
        if (!areAlmostEqual(value, args.bgArgs.getsizef_hmax())) {
            surfaceIndex[value].push_back(i);
        }
    }

    // 同理处理线 (Curve)
    for (int i = 0; i < args.curveFieldSize.size(); ++i) {
        double value = args.curveFieldSize[i];
        if (!areAlmostEqual(value, args.bgArgs.getsizef_hmax())) {
            curveIndex[value].push_back(i);
        }
    }

    // for (auto pair : surfaceIndex) {
    //    TiGER::SizingFunc::setCurveSize(bkgmPointer, pair.second[0], pair.second[1], pair.first, sizingmanager);
    // }
    std::map<std::string, TiGER::BoundaryCondition> mp = {
        {"WALL",      TiGER::Wall    },
        {"SYMM",      TiGER::Symmetry},
        {"FAR_FIELD", TiGER::Farfield},
    };

    // anisotropic surface mesh 
    // 各向异性表面网格生成
    std::cout << " ---- anisotropic surfacemesh generate begin ----" << std::endl;

    // TODO: 写入参数文件
    // TODO: 指定 面id， 指定 曲线id（作为各向异性生长的方向）
    // TODO: 指定 初始层高、各向异性生长最大层数
    // TODO: 指定 尺寸场大小
    TiGER::SizingFunction size_field2 = [](const double& x, const double& y, const double& z) {
        return 40;
        };
    // std::vector<int> aniso{0, 1};
    std::vector<int> aniso{};
    // std::vector<int> aniso{23, 21, 33, 20, 48, 17, 19, 18, 32, 31, 30, 45};
    // std::vector<int> wallCurve{1, 3, 4, 6};
    // std::unordered_set<int> wallCurve{ 46, 49 };  // A320配置
    std::vector<int> wallCurve{58, 59, 53, 48, 88, 92, 46, 83, 131, 130, 52, 50, 37, 91, 87, 86};  // F6配置
    // std::vector<int> matchCurve{0, 2, 5};
    // std::unordered_set<int> matchCurve{ 42, 51 };  // A320配置
    std::vector<int> matchCurve{64, 57, 55, 54, 45, 42, 39, 38, 35, 32, 51, 49, 69, 68, 67, 71,
    95, 94, 93, 90, 85, 84, 129, 136};  // F6配置，mathcurve的相邻边，本来想自动匹配的，但是有些曲线无法匹配

    std::unordered_set<int> changeSurface{};
    // std::vector<int> changeSurface{24, 56};
    double initHeight = 2;

    TiGER::SurfaceMesh global_surface_mesh;
    TiGER::SizingFunction size_field_const;
    TiGER::CurveParameters argsLinemesh;

    std::vector<TiGER::LineMesh> linemesh(geometry.curves_.size());
    TiGER::AnisotropicSurfaceParametersTri anisoArgs;
    TiGER::IsotropicSurfaceParametersTri isoArgs;
    anisoArgs.setgrid2d_MaxLayer(150);
    anisoArgs.setgrid2d_growth_ratio(1.2);
    // anisoArgs.setgrid2d_Angle_threshold(20);
    // anisoArgs.setgrid2d_Topology_priority(false);
    std::vector<TiGER::LineMesh> boundarySegments;
    std::vector<std::shared_ptr<TiGER::GeometryCurve>> curves;
    std::vector<TiGER::SurfaceMesh> local_surface_mesh(geometry.surfaces_.size());
    // anisoArgs.setgrid2d_MaxLayer()
    std::map<int, bool> surfaceHasDiscret;
    std::map<int, bool> curveHasDiscret;
    std::cout << 1 << std::endl;
    if (aniso.size()) {
        // descrete aniso surfaces
        for (const auto& surfaceId : aniso) {
            surfaceHasDiscret[surfaceId] = true;
            // descrete wall curves
            for (const auto& curveid : geometry.topo_surf_to_curves_[surfaceId]) {
                if (curveHasDiscret[curveid]) {
                    continue;
                }
                curveHasDiscret[curveid] = true;
                TiGER::discretize_curve::PCurve_LGrid_Legacy(geometry.curves_[curveid],
                    size_field2,
                    argsLinemesh,
                    linemesh[curveid]);
                linemesh[curveid].boundary_condition = { TiGER::BoundaryCondition::Null };
            }

            // 存储该面的所有边界曲线
            curves.resize(geometry.topo_surf_to_curves_[surfaceId].size());
            for (int i = 0; i < geometry.topo_surf_to_curves_[surfaceId].size(); ++i) {
                curves[i] = geometry.curves_[geometry.topo_surf_to_curves_[surfaceId][i]];
            }
            // 设置 wall 边界条件
            for (const auto& curveid : wallCurve) {
                auto iter = std::find(geometry.topo_surf_to_curves_[surfaceId].begin(),
                    geometry.topo_surf_to_curves_[surfaceId].end(),
                    curveid);

                if (iter != geometry.topo_surf_to_curves_[surfaceId].end()) {
                    linemesh[curveid].boundary_condition = { TiGER::BoundaryCondition::Wall,
                                                            initHeight };//初始层高
                }
            }
            // matchnopush boundary
            for (const auto& curveid : matchCurve) {
                const auto& iter = std::find(geometry.topo_surf_to_curves_[surfaceId].begin(),
                    geometry.topo_surf_to_curves_[surfaceId].end(),
                    curveid);
                if (iter != geometry.topo_surf_to_curves_[surfaceId].end()) {
                    if (linemesh[curveid].boundary_condition.bctype > 0) {
                        linemesh[curveid].boundary_condition = { TiGER::BoundaryCondition::Null };
                        continue;
                    }
                    linemesh[curveid].boundary_condition = { TiGER::BoundaryCondition::MatchNoPush };
                }
            }

            boundarySegments.resize(geometry.topo_surf_to_curves_[surfaceId].size());
            std::map<int, int> boundaryMap; // 为了从 segment 中取出 linemesh
            for (int i = 0; i < geometry.topo_surf_to_curves_[surfaceId].size(); ++i) {
                boundarySegments[i] = linemesh[geometry.topo_surf_to_curves_[surfaceId][i]];
                boundaryMap[i] = geometry.topo_surf_to_curves_[surfaceId][i];
            }

            try {
                TiGER::discretize_surface::PSurf_TGrid_AFLR(geometry.surfaces_[surfaceId],
                    curves,
                    anisoArgs,
                    boundarySegments,
                    size_field2,
                    local_surface_mesh[surfaceId]);
                // 打印出来, 打印单个面
                local_surface_mesh[surfaceId].bc.add_entity_to_boundary(
                    0,
                    TiGER::BoundaryCondition::Wall,
                    "single");
                std::string cgnsPath = "aniso_" + std::to_string(surfaceId) + ".cgns";
                local_surface_mesh[surfaceId].attribute_cell_int =
                    local_surface_mesh[surfaceId].regions;
                // local_surface_mesh[surfaceId].attribute_int =
                // local_surface_mesh[surfaceId].regions;
                std::cout << "  [Aniso Surface " << surfaceId << "] Nodes: " 
                          << local_surface_mesh[surfaceId].coords.size() 
                          << ", Triangles: " << local_surface_mesh[surfaceId].tris.size() << std::endl;
                TiGER::writeCGNS(cgnsPath.c_str(), local_surface_mesh[surfaceId]);
                TiGER::writeMesh("output_stage3_aniso_surface_" + std::to_string(surfaceId) + ".vtk", 
                                local_surface_mesh[surfaceId]);
                local_surface_mesh[surfaceId].attribute_cell_int.clear();
                local_surface_mesh[surfaceId].bc.entity_to_boundary.clear();

            }
            catch (const std::exception& ex) {
                std::cout << ex.what() << std::endl;
            }
            // 从这里拿出来matchnopush线网格和 null 线网格放入linemesh中
            for (int i = 0; i < boundarySegments.size(); ++i) {
                linemesh[boundaryMap[i]] = boundarySegments[i];
            }
        }
    }
    if (changeSurface.size()) {
        // change linemesh boundary.
        for (const auto& surfaceid : changeSurface) {

            curves.resize(geometry.topo_surf_to_curves_[surfaceid].size());
            for (int i = 0; i < geometry.topo_surf_to_curves_[surfaceid].size(); ++i) {
                curves[i] = geometry.curves_[geometry.topo_surf_to_curves_[surfaceid][i]];
            }

            boundarySegments.resize(geometry.topo_surf_to_curves_[surfaceid].size());
            for (int i = 0; i < geometry.topo_surf_to_curves_[surfaceid].size(); ++i) {
                linemesh[geometry.topo_surf_to_curves_[surfaceid][i]].boundary_condition = {
                    TiGER::BoundaryCondition::Wall,
                    initHeight };
                boundarySegments[i] = linemesh[geometry.topo_surf_to_curves_[surfaceid][i]];
            }

            try {
                TiGER::discretize_surface::PSurf_TGrid_AFLR(geometry.surfaces_[surfaceid],
                    curves,
                    anisoArgs,
                    boundarySegments,
                    size_field2,
                    local_surface_mesh[surfaceid]);
                surfaceHasDiscret[surfaceid] = true;
            }
            catch (const std::exception& ex) {
                std::cerr << "Error: " << ex.what() << std::endl;
            }
        }
    }
    
    // 剩余面做各向同性面网格
    
    // ========================================================================
    // [Stage 3] 曲线离散化 (Curve Discretization)
    // ========================================================================
    // 对所有几何曲线进行离散化，生成线网格（LineMesh），作为表面网格生成的边界约束
    std::cout << "\n========== STAGE 3: Curve Discretization ==========" << std::endl;
    int totalCurveNodes = 0;
    for (int curveId = 0; curveId < geometry.curves_.size(); ++curveId) {
        if (curveHasDiscret[curveId]) {
            continue;
        }

        double value = args.curveFieldSize[curveId];
        // 如果曲线有指定的尺寸大小，则使用固定尺寸；否则使用全局尺寸场
        if (value != (curveId >= geometry_nobbox.curves_.size() ? args.bgArgs.getsizef_hmax() * 10
            : args.bgArgs.getsizef_hmax())) {
            size_field_const = [&](const double& x, const double& y, const double& z) {
                return value;
            };
            std::cout << "size: " << value << std::endl;
            TiGER::discretize_curve::PCurve_LGrid_Legacy(geometry.curves_[curveId],
                size_field_const,
                argsLinemesh,
                linemesh[curveId]);
        }
        else {
            TiGER::discretize_curve::PCurve_LGrid_Legacy(geometry.curves_[curveId],
                size_field,
                argsLinemesh,
                linemesh[curveId]);
        }
        curveHasDiscret[curveId] = true;
        totalCurveNodes += linemesh[curveId].coord.size();
    }
    std::cout << "Total curves: " << geometry.curves_.size() << std::endl;
    std::cout << "Total curve nodes: " << totalCurveNodes << std::endl;
    
    // 输出所有曲线网格
    TiGER::LineMesh allCurvesMesh;
    for (const auto& lm : linemesh) {
        size_t offset = allCurvesMesh.coord.size();
        allCurvesMesh.coord.insert(allCurvesMesh.coord.end(), lm.coord.begin(), lm.coord.end());
    }
    
    // ========================================================================
    // [Stage 4] 各向同性表面网格生成 (Isotropic Surface Mesh)
    // ========================================================================
    // // 使用 AFT (Advancing Front Technique) 算法根据边界线网格生成表面三角形网格
    std::cout << "\n========== STAGE 4: Isotropic Surface Meshing ==========" << std::endl;
    for (int surfaceId = 0; surfaceId < geometry.surfaces_.size(); ++surfaceId) {
        if (surfaceHasDiscret[surfaceId]) {
            continue;
        }
        std::cout << "Discrete surface: [" << surfaceId << "]\n";
        std::vector<TiGER::LineMesh> boundary;
        for (const auto& surfaceCurveid : geometry.topo_surf_to_curves_[surfaceId]) {
            boundary.push_back(linemesh[surfaceCurveid]);
        }
        isoArgs.setgrid2d_OutputInformation(true);
        TiGER::discretize_surface::PSurf_TGrid_AFT(geometry.surfaces_[surfaceId],
            boundary,
            isoArgs,
            size_field,
            local_surface_mesh[surfaceId]);
    }
    std::cout << "========================================================\n" << std::endl;

    // ========================================================================
    // [Stage 5 & 6] 表面网格合并与方向重置
    // ========================================================================
    std::cout << "\n========== STAGE 5: Merging Surface Meshes ==========" << std::endl;
    TiGER::mergeMesh(local_surface_mesh, global_surface_mesh);
    std::cout << "Merged surface mesh nodes: " << global_surface_mesh.coords.size() << std::endl;
    std::cout << "Merged surface mesh triangles: " << global_surface_mesh.tris.size() << std::endl;
    TiGER::writeMesh("output_stage5_merged_surface_before_orient.vtk", global_surface_mesh);
    std::cout << "Output: output_stage5_merged_surface_before_orient.vtk" << std::endl;
    std::cout << "=====================================================\n" << std::endl;

    int mesh_point_num = global_surface_mesh.coords.size();
    int mesh_tri_num = global_surface_mesh.tris.size();
    std::vector<std::vector<double>> point_list(mesh_point_num);
    std::vector<std::vector<int>> facet_list(mesh_tri_num);
    std::vector<int> blockMark;
    // 填充点坐标
    for (int i = 0; i < mesh_point_num; i++) {
        point_list[i].push_back(global_surface_mesh.coords[i][0]);
        point_list[i].push_back(global_surface_mesh.coords[i][1]);
        point_list[i].push_back(global_surface_mesh.coords[i][2]);
    }
    // 填充三角形面片
    for (int i = 0; i < mesh_tri_num; i++) {
        facet_list[i].push_back(global_surface_mesh.tris[i][0]);
        facet_list[i].push_back(global_surface_mesh.tris[i][1]);
        facet_list[i].push_back(global_surface_mesh.tris[i][2]);
    }
    // 调用 TiGER::resetOrientations 函数
    std::cout << "\n========== STAGE 6: Reset Surface Orientations ==========" << std::endl;
    TiGER::resetOrientations(point_list, facet_list, blockMark);

    // 输出 blockMark 的第一个元素
    std::cout << "Block orientation mark: " << blockMark[0] << std::endl;
    // 更新三角形面片
    // 修正顶点存储顺序
    for (int i = 0; i < facet_list.size(); i++) {
        global_surface_mesh.tris[i][0] = facet_list[i][0];
        global_surface_mesh.tris[i][1] = facet_list[i][1];
        global_surface_mesh.tris[i][2] = facet_list[i][2];
    }
    TiGER::writeMesh("output_stage6_surface_after_orient.vtk", global_surface_mesh);
    std::cout << "Output: output_stage6_surface_after_orient.vtk" << std::endl;
    std::cout << "=========================================================\n" << std::endl;

    // ========================================================================
    // [Stage 7] 边界条件设置 (BC Tagging)
    // ========================================================================
    // 将配置文件中定义的边界条件 (BC) 应用到表面网格的对应 Face ID 上
    std::cout << "\n========== STAGE 7: Set Boundary Conditions ==========" << std::endl;
    for (BC bc : args.bcInfo.vecBC) {
        std::cout << "BC [" << bc.name << "] Type: " << bc.type << " -> Faces: ";
        for (int i : bc.faceIDs) {
            std::cout << i << " ";
            if (bc.type == "Fin" || bc.type == "SYMM") {
                continue;
            }
            // 将实体 ID 添加到边界条件映射中
            global_surface_mesh.bc.add_entity_to_boundary(i, mp[bc.type], bc.name);
        }
        std::cout << std::endl;
    }
    TiGER::writeMesh("output_stage7_surface_with_bc.vtk", global_surface_mesh);
    std::cout << "Output: output_stage7_surface_with_bc.vtk" << std::endl;
    std::cout << "======================================================\n" << std::endl;

    TiGER::VolumeMesh prismvmesh;
    TiGER::SurfaceMesh out_boundary_mesh;
    TiGER::SurfaceMesh tris_boundary_mesh;
    std::vector<int> tris_boundary_point_l2g;
    
    // ========================================================================
    // [Stage 8] 边界层网格生成 (Prism Layer / ALM)
    // ========================================================================
    // 使用 ALM (Advancing Layers Method) 从表面网格向内/外各向异性生长生成棱柱网格
    std::cout << "\n========== STAGE 8: Generate Boundary Layer (Prisms) ==========" << std::endl;
    std::cout << "Boundary layer parameters:" << std::endl;
    std::cout << "  - First layer height: " << args.bdryArgs.getvgrid_step_length() << std::endl;
    std::cout << "  - Number of layers: " << args.bdryArgs.getvgrid_number_of_layer() << std::endl;
    std::cout << "  - Growth ratio: " << args.bdryArgs.getvgrid_ratio() << std::endl;
    
    TiGER::ptgrid_alm::PGrid_ALM(global_surface_mesh,
        geometry.surfaces_,
        args.bdryArgs,
        prismvmesh,
        out_boundary_mesh,
        tris_boundary_mesh,
        tris_boundary_point_l2g);
    
    std::cout << "Boundary layer mesh generated:" << std::endl;
    std::cout << "  - Prism elements: " << prismvmesh.prisms.size() << std::endl;
    std::cout << "  - Prism mesh nodes: " << prismvmesh.coords.size() << std::endl;
    std::cout << "  - Bottom surface triangles: " << out_boundary_mesh.tris.size() << std::endl;
    std::cout << "  - Top surface triangles: " << tris_boundary_mesh.tris.size() << std::endl;
    std::cout << "  - Top surface nodes: " << tris_boundary_mesh.coords.size() << std::endl;
    
    TiGER::writeMesh("output_stage8_prism_volume.vtk", prismvmesh);
    TiGER::writeMesh("output_stage8_prism_bottom_surface.vtk", out_boundary_mesh);
    TiGER::writeMesh("output_stage8_prism_top_surface.vtk", tris_boundary_mesh);
    std::cout << "Output: output_stage8_prism_volume.vtk" << std::endl;
    std::cout << "        output_stage8_prism_bottom_surface.vtk" << std::endl;
    std::cout << "        output_stage8_prism_top_surface.vtk" << std::endl;
    std::cout << "===============================================================\n" << std::endl;

    out_boundary_mesh.bc = global_surface_mesh.bc;
    TiGER::VolumeMesh tetvmesh;
    
    // ========================================================================
    // [Stage 9] 四面体体网格生成 (Tetrahedral / Delaunay)
    // ========================================================================
    // 以边界层顶面为边界，生成剩余空间的四面体体网格 (约束 Delaunay 三角化)
    std::cout << "\n========== STAGE 9: Generate Tetrahedral Mesh ==========" << std::endl;
    std::cout << "Input surface for tetrahedralization:" << std::endl;
    std::cout << "  - Surface triangles: " << tris_boundary_mesh.tris.size() << std::endl;
    std::cout << "  - Surface nodes: " << tris_boundary_mesh.coords.size() << std::endl;
    
    TiGER::tetrahedral_mesh::TetGrid_DT(tris_boundary_mesh,
        args.tetArgs,
        tetvmesh,
        size_field);
    
    std::cout << "Tetrahedral mesh generated:" << std::endl;
    std::cout << "  - Tetrahedral elements: " << tetvmesh.tetras.size() << std::endl;
    std::cout << "  - Tetrahedral mesh nodes: " << tetvmesh.coords.size() << std::endl;
    
    TiGER::writeMesh("output_stage9_tetrahedral_volume.vtk", tetvmesh);
    std::cout << "Output: output_stage9_tetrahedral_volume.vtk" << std::endl;
    std::cout << "========================================================\n" << std::endl;

    TiGER::VolumeMesh globalvmesh;
    
    // ========================================================================
    // [Stage 10] 体网格合并 (Merge Volume Mesh)
    // ========================================================================
    // 合并棱柱边界层网格和四面体内部网格，形成最终的混合网格
    std::cout << "\n========== STAGE 10: Merge Volume Meshes ==========" << std::endl;
    TiGER::mergeMesh({ prismvmesh, tetvmesh }, globalvmesh);
    
    std::cout << "\n*** FINAL MESH STATISTICS ***" << std::endl;
    std::cout << "======================================" << std::endl;
    std::cout << "Volume Elements:" << std::endl;
    std::cout << "  - Tetrahedra:  " << globalvmesh.tetras.size() << std::endl;
    std::cout << "  - Pyramids:    " << globalvmesh.pyramids.size() << std::endl;
    std::cout << "  - Prisms:      " << globalvmesh.prisms.size() << std::endl;
    std::cout << "  - Hexahedra:   " << globalvmesh.hexs.size() << std::endl;
    int total_elements = globalvmesh.tetras.size() + globalvmesh.pyramids.size() + 
                         globalvmesh.prisms.size() + globalvmesh.hexs.size();
    std::cout << "  - Total:       " << total_elements << std::endl;
    std::cout << "Total Nodes:     " << globalvmesh.coords.size() << std::endl;
    std::cout << "======================================" << std::endl;
    
    TiGER::writeMesh("output_stage10_final_volume_mesh.vtk", globalvmesh);
    std::cout << "Output: output_stage10_final_volume_mesh.vtk" << std::endl;
    std::cout << "===================================================\n" << std::endl;

    // ========================================================================
    // [Stage 11] 文件输出 (CGNS)
    // ========================================================================
    // 将最终网格和边界条件写入 CGNS 文件，供 CFD 求解器使用
    std::cout << "\n========== STAGE 11: Write CGNS File ==========" << std::endl;
    std::string cgns_path = dirName + "/" + fileName + "_CGNS.cgns";
    std::cout << "CGNS output path: " << cgns_path << std::endl;
    writeCGNS(cgns_path, global_surface_mesh, globalvmesh);
    std::cout << "CGNS file written successfully!" << std::endl;
    std::cout << "===============================================\n" << std::endl;
    
    std::cout << "\n*** ALL STAGES COMPLETED ***" << std::endl;
}

#pragma optimize("", on)
