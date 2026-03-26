#pragma once
#ifndef CREATE_GEOMETRY_H_
#define CREATE_GEOMETRY_H_
#include "../../include/common/definitions.h"
#include "./geometry_interface_parameters.h"
#include "../common/alias.h"
#include "./geometry_data_struct.h"
#include "../common/mesh_data_struct.h"
#include "../../include/liwgeom/geometry_extinfo.h"
#include "dis.h"
#include "VGeometry_data.h"

namespace TiGER {

// io相关函数
/**
 * @brief 读取几何到内存中
 *
 * 该函数从指定的文件中读取几何数据，并将其加载到内存中的几何对象中。
 * 支持的文件格式包括 stp, igs, step, iges, sat, brep, x_t 等。
 *
 * @param[in] filename 读入文件名，支持多种几何文件格式。
 * @param[out] geometry 加载后的几何数据对象。
 * @param[in] args 读取几何时使用的参数，可以包含解析精度、坐标变换等设置。
 **/

Tiger_API void readGeometry(const std::string &filename,
                            TiGER::Geometry &geometry,
                            const readModelParameters &args);

/**
 * @brief 将IGES文件转换为STEP文件
 *
 * 该函数将一个IGES格式的文件转换为STEP格式，通常用于CAD系统之间的数据交换。
 *
 * @param[in] igesFileName 输入的IGES文件名。
 * @param[in] stepFileName 输出的STEP文件名。
 * @return int 转换是否成功，成功返回0，失败返回非0值。
 **/
Tiger_API int exportSTEP(const std::string &igesFileName, const std::string &stepFileName);

/**
 * @brief 将几何输出为STEP文件
 *
 * 该函数将一个几何模型为STEP格式。
 *
 * @param[in] geom 几何模型。
 * @param[in] stepFileName 输出的STEP文件名。
 * @return int 转换是否成功，成功返回0，失败返回非0值。
 **/
Tiger_API int exportSTEP(TiGER::Geometry &geom, const std::string &FileName);


//离散化相关函数
/**
 * @brief 生成STL（离散背景网格）
 *
 * 该函数将输入的几何对象进行离散化，生成STL格式的网格数据（主要是面网格），
 * 用于后续的网格生成或可视化。
 *
 * @param[in] geometry 几何文件，包含需要离散化的几何对象。
 * @param[out] surfaceOut 生成的STL面网格。
 * @param[in] arg_stl 离散化的相关参数，如网格尺寸、精度等。
 **/
Tiger_API void tessellateGeometry(TiGER::Geometry &geometry,
                                  TiGER::SurfaceMesh &surfaceOut,
                                  TiGER::generateStlParameters &arg_stl);

Tiger_API void tessellateGeometry(TiGER::Geometry &geometry,
                                  TiGER::SurfaceMesh &surfaceOut,
                                  TiGER::generateStlParameters &arg_stl,
                                  Ext_Info &ext);

// 对标parasolid
//Tiger_API void tessellateGeometry(const TiGER::Geometry &geo,
//                                  const TiGER::generateStlParameters &argl,
//                                  TiGER::SurfaceMesh &stl,
//                                  std::vector<std::vector<int>> &faceEdgeIds);
Tiger_API void tessellateGeometry(const TiGER::Geometry &geo,
                                  const TiGER::generateStlParameters &argl,
                                  TiGER::SurfaceMesh &stl,
                                  std::vector<TiGER::SurfaceMesh> &surfsOut,
                                  std::vector<TiGER::LineMesh> &linesOut);

/**
 * @brief 生成STL（离散背景网格）带有DT优化
 *
 * 该函数生成STL网格并对网格进行DT优化，适用于一些需要进行高效网格处理的情况。
 *
 * @param[in] geometry 几何文件，包含需要离散化的几何对象。
 * @param[out] surfaceOut 生成的优化后的STL面网格。
 * @param[in] arg_stldt 离散化和DT优化的相关参数。
 **/
Tiger_API void tessellateGeometry(TiGER::Geometry &geometry,
                                  TiGER::SurfaceMesh &surfaceOut,
                                  TiGER::generateStlDTParameters &arg_stldt);

//布尔相关函数
//  布尔操作，包括交、并、差
Tiger_API TiGER::Geometry booleanUnion(const TiGER::Geometry &argument,
                                       const TiGER::Geometry &tool,
                                       double tolerance = 1e-7);
Tiger_API std::vector<TiGER::Geometry> booleanIntersection(const TiGER::Geometry &argument,
                                                           const TiGER::Geometry &tool,
                                                           double tolerance = 1e-7);
Tiger_API TiGER::Geometry booleanIntersectionSingle(const TiGER::Geometry &argument,
                                                    const TiGER::Geometry &tool,
                                                    double tolerance = 1e-7);
Tiger_API std::vector<TiGER::Geometry> booleanDifference(const TiGER::Geometry &argument,
                                                         const TiGER::Geometry &tool,
                                                         double tolerance = 1e-7);
Tiger_API TiGER::Geometry booleanDifferenceSingle(const TiGER::Geometry &argument,
                                                  const TiGER::Geometry &tool,
                                                  double tolerance = 1e-7);
// 执行布尔操作，并对布尔后的几何进行分割
Tiger_API std::vector<TiGER::Geometry> dealBooleanAndSplitBody(TiGER::Geometry &geo);

/**
 * @brief 对输入几何模型做布尔操作，主要处理体干涉模型
 *
 * @param[in] geoinput 待处理几何
 * @param[out]  geo 经布尔操作后的几何
 *
 **/
Tiger_API void dealGeometryModelbyBoolean(const TiGER::Geometry &geoinput, TiGER::Geometry &geo);
/**
 * @brief 对输入几何模型做布尔操作，主要处理面干涉模型
 *
 * @param[in] geoinput 待处理几何
 * @param[out]  geo 经布尔操作后的几何
 *
 **/
Tiger_API void dealFaceInterference(TiGER::Geometry &geoinput, TiGER::Geometry &geo);
/**
 * @brief 根据材料优先级对输入的几何模型进行布尔操作，并输出不带重复面的离散模型
 *
 * @param[in] inputPath 待处理模型路径
 * @param[out] outPath 输出的离散模型路径
 * @param[in] materials_order 输入的Shape和优先级的映射关系,"1"优先级最高
 *
 **/
Tiger_API void dealGeometryModelbyBoolean(std::string &inputShapes,
                                          TiGER::Geometry &geo,
                                          std::unordered_map<std::string, int> &materials_order);

/**
 * @brief 根据材料优先级对输入的几何模型进行布尔操作，并构建面索引和材料名字的对应关系
 *
 * @param[in] inputPath 待处理模型路径
 * @param[out] geo 输出的几何模型
 * @param[in] materials_order 输入的Shape和优先级的映射关系
 * @param[in] mapFace2Material 面id以及材料名字的对应关系
 *
 **/
Tiger_API void dealGeometryModelbyBoolean(std::string &filePath,
                                          TiGER::Geometry &geo,
                                          std::unordered_map<std::string, int> &materials_order,
                                          std::unordered_map<int, std::string> &mapFace2Material);


// 几何体构建相关函数
/**
 * @brief 构建简单几何体
 *
 * 该函数根据给定的中心点和尺寸创建一个包围盒（立方体），可用于计算几何物体的边界。
 *
 * @param[in] CreateGeometryPara 几何体构建参数类，包括构建的几何体类型，构建该类型几何体所需的各参数。
 * @return Geometry 创建的几何体对象。
 **/

Tiger_API TiGER::Geometry createGeometry(const CreateGeometryPara &req);

// 虚操作相关函数
/**
 * @brief 进行短边合并
 *
 * @param[in/out] geo 待处理几何
 * @param[in] minlength 合并的边长阈值，小于设定阈值的边将考虑进行合并
 * @param[in] angle 合并的边切向夹角阈值，小于设定阈值的边将考虑进行合并
 *
 **/
//Tiger_API void mergeShortEdge(TiGER::Geometry &geo, const double &minlength, const double &angle);

/**
 * @brief 基于remesh的虚面合并
 *
 * @param[in] geo_input 待处理几何
 * @param[out] geo_output 经过合并后的几何
 * @param[in] para 虚面合并相关参数，包括面积，面法向夹角等
 *
 **/
Tiger_API void mergeVGeometrySurface(TiGER::Geometry &geo_input,
                                     TiGER::Geometry &geo_output,
                                     TiGER::MergeParams &para);

/**
 * @brief 通过remesh对虚面合并后的几何进行网格生成 (连续几何)
 *
 * @param[in] geo 待处理几何
 * @return  SurfaceMesh 经remesh生成的网格
 *
 **/
Tiger_API TiGER::SurfaceMesh meshVGeometrySurface(TiGER::Geometry &geo);
/**
 * @brief 基于离散几何的虚面合并
 *
 * @param[in] geoinput 待处理几何
 * @param[in]  mergeSurfacesSet 需要进行合并的面id，内层vector表示哪些面合并为一张虚面
 * @return 经过虚合并的几何
 *
 **/
Tiger_API TiGER::Geometry mergeVirtualTopology(TiGER::Geometry &geoinput,
                                               std::vector<std::vector<int>> &mergeSurfacesSet);

/**
 * @brief 基于离散几何的虚边合并
 *
 * @param[in/out] geo 待处理几何
 * @param[in] length 长度阈值
 * @param[in]  angle 角度阈值
 *
 **/
Tiger_API void mergeVGeometryCurves(TiGER::Geometry &geo, double length = 50, double angle = 30);

// 几何处理/修复相关函数
/**
 * @brief 对输入几何模型进行修复
 *
 * @param[in/out] geo 待处理几何
 * @param[in]  arg 几何修复相关参数，包括开环修复，圆环分割
 *
 **/
Tiger_API void repairGeometry(TiGER::Geometry &geo, TiGER::repairModelParameters &arg);

/**
 * @brief 修剪曲线为有效的曲线段
 *
 * 该函数对给定的曲线进行修剪，并返回修剪后的曲线段。
 *
 * @param[in] curve 原始曲线对象。
 * @param[in] real1 曲线的起始参数。
 * @param[in] real2 曲线的结束参数。
 * @return 修剪后的曲线对象。
 **/
Tiger_API std::shared_ptr<GeometryCurve> trimCurves(std::shared_ptr<GeometryCurve> curve,
                                                    double &real1,
                                                    double &real2);

/**
 * @brief 处理重复线
 *
 * 该函数对重复线进行处理，主要用于处理iges数据
 *
 * @param[in/out] Geo 几何数据，函数会根据需要对其进行修改。
 **/
Tiger_API void mergeOverlapCurves(TiGER::Geometry &Geo, double tolerance, int numSample);

// 功能函数

/**
 * @brief 将真实参数映射到法向量曲线
 *
 * 该函数将实际参数区间中的参数值映射为标准归一化区间内的值。
 *
 * @param[in] curve 曲线对象。
 * @param[in] real 真实参数值。
 * @param[out] normal 对应的法向量值。
 **/
Tiger_API void mapReal2Normal(std::shared_ptr<GeometryCurve> curve, double &real, double &normal);

/**
 * @brief 将法向量映射到真实参数曲线
 *
 * 该函数将归一化区间内的值映射为实际参数区间的参数值。
 *
 * @param[in] curve 曲线对象。
 * @param[in] normal 法向量值。
 * @param[out] real 对应的真实参数值。
 **/
Tiger_API void mapNormal2Real(std::shared_ptr<GeometryCurve> curve, double &real, double &normal);

/**
 * @brief 计算两个几何面之间的最短距离
 *
 * @param[in] GeometrySurface 几何面1
 * @param[in] GeometrySurface 几何面2
 * @return double 两面之间的最短距离
 *
 **/
Tiger_API double MinDistance(const GeometrySurface &s1, const GeometrySurface &s2);
// 根据输入几何的body信息，对Geometry对象进行分割
Tiger_API std::vector<TiGER::Geometry> splitGeometry(TiGER::Geometry &geo);

/**
 * @brief 合并两个几何对象
 *
 * 该函数将两个几何对象合并为一个新的几何对象，适用于处理复杂的几何形状组合。
 *
 * @param[in] geom1 第一个几何对象。
 * @param[in] geom2 第二个几何对象。
 * @return Geometry 合并后的几何对象。
 **/
Tiger_API Geometry mergeGeometries(const Geometry &geom1, const Geometry &geom2);
/**
 * @brief 合并两个几何对象
 *
 * 该函数将两个几何对象合并为一个新的几何对象，适用于处理复杂的几何形状组合。
 *
 * @param[in] mergeSet 需要合并的几何对象。
 * @param[in] booleanopt 控制是否对交叠部分进行分割。
 * @return Geometry 合并后的几何对象。
 **/
TiGER::Geometry mergeGeometries(std::vector<TiGER::Geometry> &mergeSet, bool booleanopt);

//Tiger_API void create_temp(TiGER::Geometry &cf,std::vector<std::array<double,3>>& pts);
//
//Tiger_API void mergeCurves(TiGER::Geometry &cf);
//Tiger_API std::vector<std::vector<int>> groupFacesByNormalAngle(
//    const TiGER::Geometry &geo,
//    double angle_thresh_rad,
//    bool ignoreNormalDirection = false,
//    bool onlyManifoldEdges = false);

//Tiger_API bool gm32stp(const std::string &gm3file, const std::string &stepfile);
//
//Tiger_API bool stp2gm3(const std::string &stepPath, const std::string &gm3OutPath);
//Tiger_API void generateMesh(const std::string &inputPath, double &len, const std::string &outputPath);
Tiger_API std::array<double, 3> getNormalAtPoint(
    const std::shared_ptr<TiGER::GeometrySurface>& surf,
    const std::array<double, 3>& point);
Tiger_API TiGER::Geometry buildRegionSubMeshes(const TiGER::SurfaceMesh &mesh);
Tiger_API TiGER::Geometry createBox(const std::array<double, 3> &center,
                             const std::array<double, 3> &dimensions);
} // namespace TiGER
#endif


