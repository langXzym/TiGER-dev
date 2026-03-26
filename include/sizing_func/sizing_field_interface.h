#pragma once
#include "./sizing_func/sizing_field_struct.h"
#include "common/definitions.h"

#include <functional>
#include <memory>

namespace TiGER {

using Handler = std::shared_ptr<SizeField>;

namespace SizingFunc {

/**
 * @brief 向尺寸场管理器中插入指定网格源
 * @param[in] handle 指定网格源的指针
 * @param[in,out] manager 尺寸场管理器(包含所有激活的源)
 */
Tiger_API void printSizingFuncVersion(std::string &printInfo);

/**
 * @brief 向尺寸场管理器中插入指定网格源
 * @param[in] handle 指定网格源的指针
 * @param[in,out] manager 尺寸场管理器(包含所有激活的源)
 */
Tiger_API void addSizingHandler(const Handler &handle, SizingManager &manager);

/**
 * @brief 从尺寸场管理器中删除指定网格源
 * @param[in] handle 待删除的网格源指针
 * @param[in,out] manager 尺寸场管理器(包含所有激活的源)
 */
Tiger_API void removeSizingHandler(const Handler &handle, SizingManager &manager);

/**
 * @brief 启用尺寸场管理器中的指定网格源
 * @param[in] handle 待启用的网格源指针
 * @param[in,out] manager 尺寸场管理器(包含所有激活的源)
 */
Tiger_API void enableSizingHandler(const Handler &handle, SizingManager &manager);

/**
 * @brief 禁用尺寸场管理器中的指定网格源
 * @param[in] handle 待禁用的网格源指针
 * @param[in,out] manager 尺寸场管理器(包含所有激活的源)
 */
Tiger_API void disableSizingHandler(const Handler &handle, SizingManager &manager);

/** @brief 查询尺寸场管理器中的指定源是否有效
 * @param[in] handle 待查询的网格源指针
 * @param[in,out] manager 尺寸场管理器
 */
Tiger_API bool querySizingHandlerValid(const Handler &handle, SizingManager &manager);

/**
 * @brief 初始化背景网格尺寸场
 * @param[in] args 背景网格参数配置
 * @return 初始化完成后的尺寸场指针
 */
Tiger_API Handler initBackGroundMeshObject(const BackGroundParameters &args);

/**
 * @brief 初始化指定类型的网格源尺寸场
 * @param[in] args 不同类型网格源参数配置
 * @return 初始化完成后的尺寸场指针
 * @note 根据传入的网格源的类型，自适应生成对应的网格源。
 */
Tiger_API Handler initSource(const SourceParameters &args);

/**
 * @brief 初始化常量尺寸场
 * @param[in] size 全局统一尺寸值
 * @return 初始化完成后的尺寸场指针
 */
Tiger_API Handler initUniformSize(double size);

/**
 * @brief 初始化用户自定义尺寸场
 * @param[in] func 用户定义的尺寸计算函数
 * @return 初始化完成后的尺寸场指针
 */
Tiger_API Handler initUserDefinedSize(const SizingFunction &func);

/**
 * @brief 根据曲线id设置曲线尺寸值
 * @param[in] handler 目标尺寸场指针
 * @param[in] faceID1 曲线ID
 * @param[in] size 目标尺寸值
 * @param[in,out] manager 尺寸场管理器
 */
Tiger_API void setCurveSize(const Handler &handler,
                            const unsigned int &faceID1,
                            const unsigned int &faceID2,
                            const double &size,
                            SizingManager &manager);

/**
 * @brief 通过曲线相邻两个面id设置曲线尺寸值
 * @param[in] handler 目标尺寸场指针
 * @param[in] faceID1 曲线的邻面1
 * @param[in] faceID2 曲线的邻面2
 * @param[in] size 目标尺寸值
 * @param[in,out] manager 尺寸场管理器
 */
Tiger_API void setCurveSize(const Handler &handler,
                            const unsigned int &id,
                            const double &size,
                            SizingManager &manager);

/**
 * @brief 设置曲面尺寸值
 * @param[in] handler 目标尺寸场指针
 * @param[in] id 曲面ID
 * @param[in] size 目标尺寸值
 * @param[in,out] manager 尺寸场管理器
 */
Tiger_API void setSurfaceSize(const Handler &handler,
                              const unsigned int &id,
                              const double &size,
                              SizingManager &manager);

/**
 * @brief 设置部件尺寸值
 * @param[in] handler 目标尺寸场指针
 * @param[in] name 部件名称
 * @param[in] size 目标尺寸值
 * @param[in,out] manager 尺寸场管理器
 * @note 暂时不可用
 */
Tiger_API void setPartSize(const Handler &handler,
                           const std::string &name,
                           const double &size,
                           SizingManager &manager);

/**
 * @brief 返回背景网格源中的离散背景网格
 * @param[in] handler 背景网格尺寸场智能指针，需确保指向有效BackgroundSizeField实例
 * @return 包含离散化背景尺寸场的三角曲面网格
 */
Tiger_API SurfaceMesh exportBackgroundMesh(const Handler &handler);

/**
 * @brief 将指定的背景网格源中的离散背景网格导出为VTK格式文件
 * @param[in] filePath 输出文件路径
 * @param[in] handler 背景网格尺寸场智能指针，需确保指向有效BackgroundSizeField实例
 */
Tiger_API void exportBackgroundMeshToVTK(const std::string &filePath, const Handler &handler);

/**
 * @brief 获取尺寸场查询函数对象
 * @param[in] manager 尺寸场管理器(包含所有激活的源)
 * @return SizingFunction 尺寸查询函数对象
 *
 * @typedef SizingFunction 尺寸查询函数类型
 * std::function<double(const double&,const double&,const double&)>
 * 表示接受(x,y,z)坐标返回尺寸值的函数对象
 */
Tiger_API SizingFunction getSizingFunction(SizingManager &manager);

/**
 * @brief 获取指定空间位置处的综合尺寸值
 * @param[in] x 查询点的X坐标
 * @param[in] y 查询点的Y坐标
 * @param[in] z 查询点的Z坐标
 * @param[in] manager 尺寸场管理器(包含所有激活的源)
 * @return double 计算得到的综合尺寸值
 * @note 计算过程：
 *       - 综合所有激活源在该点的影响
 *       - 考虑各尺寸源的权重和衰减关系
 *       - 返回最优尺寸建议值
 */
Tiger_API double getSizingValue(const double &x,
                                const double &y,
                                const double &z,
                                SizingManager &manager);

///**
// * @brief 根据给定的路径从给定的vtk文件中恢复背景尺寸场
// * @param[in] filePath 给定的vtk文件的路径
// * @param[in,out] bkgSizefield 指向BackgroundSizeField实例的指针
// * @return -  0 成功导入背景网格
// *         - -1 给定路径的vtk文件不存在
// *         - -2 指定的vtk文件中不含有背景网格插值
// */
//Tiger_API int initialBackgroundMeshFromVTK(const std::string &filePath, Handler &bkgSizefield);

/**
 * @brief 根据给定的表面网格中恢复背景尺寸场
 * @param[in] surf 给定的背景网格
 * @param[in,out] bkgSizefield 指向BackgroundSizeField实例的指针
 * @return -  0 成功导入背景网格
 *         -  2 指定的SurfaceMesh中不含有背景网格插值
 */
Tiger_API Handler initialBackgroundSourceFromSurfaceMesh(const TiGER::SurfaceMesh &surf);

///**
// * @brief 更新指定网格源的参数配置（背景网格除外）
// * @param[in] handler 目标网格源
// * @param[in] args 网格参数配置对象
// * @note - 要求网格源类型与参数类型必须严格匹配
// */
//Tiger_API void updateSourceParameters(Handler &handler, const SourceParameters &args);
//
///**
// * @brief 更新背景网格源的参数配置
// * @param[in] handler 背景网格源
// * @param[in] args 背景网格参数对象
// */
//Tiger_API void updateBackgroundSourceParameters(Handler &handler, const BackGroundParameters &args);
//
///**
// * @brief 更新常量网格源的尺寸
// * @param[in] handler 常量网格源
// * @param[in] size 常量尺寸
// */
//Tiger_API void updateUniformSize(Handler &handler, const double size);
//
///**
// * @brief 更新自定义函数网格源的函数实现
// * @param[in] handler 自定义函数网格源
// * @param[in] func 新定义的尺寸计算函数
// */
//Tiger_API void updateUserDefinedSizefield(Handler &handler, const SizingFunction &func);
//
///**
// * @brief 获取基本网格源的内置参数（背景网格源/边界驱动网格源/通用几何网格源除外）
// * @param[in] handler 基本网格源
// * @return 基本网格源参数的指针
// */
//Tiger_API std::shared_ptr<SourceParameters> getCommonSourceArgs(Handler &handler);
//
///**
// * @brief 获取背景网格源的内置参数
// * @param[in] handler 背景网格源
// * @return 背景网格源参数的指针
// */
//Tiger_API std::shared_ptr<BackGroundParameters> getBackgroundSourceArgs(Handler &handler);
//
///**
// * @brief 获取通用几何网格源的内置参数
// * @param[in] handler 通用几何网格源
// * @return 通用几何网格源参数的指针
// */
//Tiger_API std::shared_ptr<GeneralsSourceParameters> getGeneralSourceArgs(Handler &handler);
//
///**
// * @brief 获取边界驱动网格源的内置参数
// * @param[in] handler 边界驱动网格源
// * @return 边界驱动网格源参数的指针
// */
//Tiger_API std::shared_ptr<BoundaryParameters> getBoundarySourceArgs(Handler &handler);

} // namespace SizingFunc
} // namespace TiGER

// namespace TiGER{
// namespace size_field {
//     /**
//      * @brief 根据输入的表面网格和背景参数生成背景网格，并将其交由尺寸场管理器管理。
//      * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
//      *                              函数执行后，管理器中将新增一个背景尺寸场实例。
//      * @param[in] SurfaceMesh 输入的表面网格数据，需包含：
//      *                        - 顶点坐标（coords）
//      *                        - 三角面片（tris）
//      *                        - 区域标记（regions）
//      *                        该数据将作为背景网格生成的几何基础。
//      * @param[in] args 背景网格生成参数，包括：
//      *                 - hmax：背景网格单元的最大特征尺寸（全局约束）
//      *                 - hmin：背景网格单元的最小特征尺寸（局部加密下限）
//      *                 - theta：曲率角，影响背景网格生成过程中角度的划分
//      *                 - beta：曲率因子，控制尺寸场对几何曲率的响应强度
//      *                 - proximity：临近因子，控制网格在邻近区域时的细化程度
//      * @note 本函数基于输入的表面网格和背景参数，生成背景网格（Background Mesh），
//      * 并在尺寸场管理器（SizingManager）中创建并维护对应的背景尺寸场（BackGroundSizefield）。
//      *
//      生成的背景尺寸场将用于协调不同尺寸场源对网格点的影响，为后续网格生成或自适应加密提供尺寸约束。
//      */
//[[deprecated("该接口已废弃，请使用initBackGroundMeshObject替代")]]
// Tiger_API void SizingFunction_setSizeField(const SurfaceMesh& SurfaceMesh, const
// BackGroundParameters& args, SizingManager& manager);
//
///**
// * @brief 根据输入的表面网格和背景参数生成背景网格，并将其交由尺寸场管理器管理。
// *
// *
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                              函数执行后，管理器中将新增一个背景尺寸场实例。
// * @param[in] SurfaceMesh 输入的表面网格数据，需包含：
// *                        - 顶点坐标（coords）
// *                        - 三角面片（tris）
// *                        - 区域标记（regions）
// *                        该数据将作为背景网格生成的几何基础。
// * @param[in] args 背景网格生成参数，包括：
// *                 - hmax：背景网格单元的最大特征尺寸（全局约束）
// *                 - hmin：背景网格单元的最小特征尺寸（局部加密下限）
// *                 - theta：曲率角，影响背景网格生成过程中角度的划分
// *                 - beta：曲率因子，控制尺寸场对几何曲率的响应强度
// *                 - proximity：临近因子，控制网格在邻近区域时的细化程度
// * @param[in] Geo 模型的几何信息对象，用于指导尺寸场更好地适应几何特征
// * @note 本函数基于输入的表面网格和背景参数，生成背景网格（Background Mesh），
// *       并在尺寸场管理器（SizingManager）中创建并维护对应的背景尺寸场（BackGroundSizefield）。
// * 生成的背景尺寸场将用于协调不同尺寸场源对网格点的影响，为后续网格生成或自适应加密提供尺寸约束。
// */
//[[deprecated("该接口已废弃，请使用initBackGroundMeshObject替代")]]
// Tiger_API void SizingFunction_setSizeField(const SurfaceMesh& SurfaceMesh,const
// BackGroundParameters& args,SizingManager& manager, const liwgeom& Geo);
//
///**
// * @brief 根据给定的尺寸值生成统一尺寸场（constantSizeField），并将其交由尺寸场管理器管理。
// * @param[in] size 统一尺寸值（需满足 size > 0），将应用于整个计算域的所有位置
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后，管理器中将新增一个常量尺寸场（constantSizeField）实例。
// * @note 本函数将创建一个全局均匀的尺寸场（constantSizeField），该尺寸场会：
// *          - 为所有网格点赋予相同的目标尺寸值
// *          - 适用于需要全局均匀网格密度的场景
// *          - 作为基础尺寸场可与其他尺寸场进行权重混合
// */
//[[deprecated("该接口已废弃，请使用initUniformSize替代")]]
// Tiger_API void setUniformSize(double size,SizingManager& manager);
//
///**
// * @brief
// 该函数在三维空间中创建点源（pointSource），用于在指定坐标位置创建局部尺寸控制源，并将创建的点源并添加到尺寸场管理器
// * @param[in] xyz 点源空间坐标
// * @param[in] args 点源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增点源实例
// * @note 典型应用场景：
// *       - 局部特征加密（如孔洞、圆角等）
// *       - 边界层网格生成
// *       - 重点区域网格控制
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addPointSource(const std::array<double,3>& xyz,const
// PointSourceParameters& args,SizingManager& manager);
//
///**
// * @brief 在指定线段位置创建线源（Line Source）并添加到尺寸场管理器
// * @param[in] xyz 线源起点与终点的坐标对
// * @param[in] args 线源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增线源实例
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addLineSource(const std::array<std::array<double,3>,2>& xyz,const
// LineSourceParameters& args,SizingManager& manager);
//
///**
// * @brief 创建三角形源并添加到尺寸场管理器，用于曲面区域的尺寸控制
// * @param[in] xyz 三角形顶点坐标组 [顶点A, 顶点B, 顶点C]
// * @param[in] args 三角形源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增三角形源实例
// * @note 适用于壳体、曲面等二维特征加密，与点源/线源共同构成完整控制体系
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addTriangleSource(const std::array<std::array<double,3>,3>&
// xyz,const TriangleSourceParameters& args,SizingManager& manager);
//
///**
// * @brief 创建立方体源并添加到尺寸场管理器，用于三维体区域的尺寸控制
// * @param[in] points 立方体8个顶点坐标 [顶点0,...,顶点7]
// * @param[in] args 立方体源属性参数集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增立方体源实例
// * @note 适用于三维实体、块体等体积特征加密
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addCubicSource(const std::array<std::array<double,3>,8>&
// points,const CubicSourceParameters& args,SizingManager& manager);
//
///**
// * @brief 创建曲线源并添加到尺寸场管理器，用于曲线路径的尺寸控制
// * @param[in] points 曲线离散顶点序列 [顶点0, ..., 顶点N]
// * @param[in] args 曲线源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增曲线源实例
// * @note 适用于曲线路径特征加密
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addCurveSource(const std::vector<std::array<double, 3>>& points,
// const CurveSourceParameters& args, SizingManager& manager);
//
///**
// * @brief 创建圆源并添加到尺寸场管理器，用于圆形区域的尺寸控制
// * @param[in] xyz 圆心坐标
// * @param[in] radius 圆半径
// * @param[in] normal 圆平面法向量
// * @param[in] args 圆源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增圆源实例
// * @note 适用于孔洞、圆环等圆形特征加密
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addCircleSource(const std::array<double, 3>& xyz, const
// std::array<double, 1>& radius, std::array<double, 3> normal, CircleSourceParameters& args,
// SizingManager& manager);
//
///**
// * @brief 创建球源并添加到尺寸场管理器，用于球形区域的尺寸控制
// * @param[in] xyz 球心坐标
// * @param[in] radius 球半径
// * @param[in] args 球源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增球源实例
// * @note 适用于球形特征、孔洞等三维加密场景
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addSphereSource(const std::array<double,3>& xyz, const
// std::array<double,1>& radius, SphereSourceParameters& args, SizingManager& manager);
//
///**
// * @brief 创建圆柱/圆台源并添加到尺寸场管理器，用于圆柱/圆台形区域的尺寸控制
// * @param[in] xyz 圆柱/圆台两端圆心坐标 [起点圆心, 终点圆心]
// * @param[in] radius 圆柱/圆台半径 [起始端半径, 终止端半径]
// * @param[in] args 圆柱/圆台源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增圆柱/圆台源实例
// * @note 适用于管道、轴类等圆柱形特征加密
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addCylinderSource(const std::array<std::array<double,3>,2>& xyz,
// const std::array<double,2>& radius, CylinderSourceParameters& args, SizingManager& manager);
//
///**
// * @brief 创建椭球源并添加到尺寸场管理器，用于椭球形区域的尺寸控制
// * @param[in] xyz 椭球中心坐标
// * @param[in] radius 椭球三轴半径 [X轴半径, Y轴半径, Z轴半径]
// * @param[in] rotation 椭球旋转矩阵(3x3)
// * @param[in] args 椭球源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增椭球源实例
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addEllipsoidSource(const std::array<double, 3>& xyz, const
// std::array<double, 3>& radius,
//                                      const Eigen::Matrix3d rotation, EllipsoidSourceParameters&
//                                      args, SizingManager& manager);
///**
// * @brief 创建通用几何源并添加到尺寸场管理器，用于任意几何模型的尺寸控制
// * @param[in] surf 输入表面网格，用于构建背景源几何
// * @param[in] args 通用源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增通用源实例
// * @param[out] avg_max 输出尺寸统计量[平均尺寸, 最大尺寸]
// * @note 实现特性：
// *       - 自动构建八叉树加速结构
// *       - 支持最近邻三角形查询
// *       - 支持范围三角形集查询
// *       - 自动计算顶点默认尺寸值
// *       - 适用于复杂几何体的自适应尺寸控制
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addGeneralSource(const SurfaceMesh& surf, GeneralSourceParameters&
// args, SizingManager& manager,
//                                     std::array<double, 2>& avg_max);
//
///**
// * @brief 创建2D多边形源并添加到尺寸场管理器，用于多边形区域的尺寸控制
// * @param[in] xyz 多边形顶点坐标序列
// * @param[in] args 多边形源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增多边形源实例
// * @note 特性说明：
// *       - 支持任意边数的凸/凹多边形
// *       - 自动处理多边形边界效应
// *       - 适用于复杂2D轮廓的精确尺寸控制
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addPolygon2DSource(const std::vector<std::array<double, 3>>& xyz,
//         Polygon2DSourceParameters& args, SizingManager& manager);
//
///**
// * @brief 创建多棱柱源并添加到尺寸场管理器，用于多棱柱形区域的尺寸控制
// * @param[in] xyz 多棱柱上下底面顶点坐标 [底面顶点序列, 顶面顶点序列]
// * @param[in] args 多棱柱源参数属性集合
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增多棱柱源实例
// * @note 特性说明：
// *       - 支持任意边数的棱柱体
// *       - 自动处理棱边尺寸过渡
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addPolygonSource(const std::array<std::vector<std::array<double,
// 3>>, 2>& xyz,
//                                    PolygonSourceParameters& args, SizingManager& manager);
//
///**
// * @brief 创建通用几何源并添加到尺寸场管理器，用于通用几何区域的尺寸控制
// * @param[in] args 通用几何源参数属性集合，包括几何表面网格
// * @param[in,out] manager 尺寸场管理器，用于管理多源尺寸场的权重分配和冲突消解。
// *                        函数执行后将新增通用几何源实例
// * @note 特性说明：
// *       - 支持任意形体的几何
// *       - 自动处理几何边的尺寸过渡
// */
//[[deprecated("该接口已废弃，请使用initSource替代")]]
// Tiger_API void SizingFunction_addGeneralGeometrySource(GeneralGeometrySourceParameters& args,
// SizingManager& manager);
//
///**
// * @brief 修改背景尺寸场中指定几何元素的尺寸值
// * @param[in] attribute_name 几何元素类型("point"/"line"/"face")
// * @param[in] attribute_index 目标元素ID集合
// * @param[in] sizing_value 要设置的尺寸值
// * @param[in,out] sf 待修改的背景尺寸场实例
// * @note 功能说明：
// *       - 支持点/线/面三种几何元素类型
// *       - 可批量修改多个元素的尺寸值
// *       - 常用于局部区域尺寸优化调整
// *       - 自动执行优化算法，使修改区域与周边平滑过渡
// */
//[[deprecated("该接口已废弃，请使用setCurveSize/setSurfaceSize/setPartSize替代")]]
// Tiger_API void SizingFunction_setAttributeSize(const std::string& attribute_name,const
// std::vector<int>& attribute_index,const double& sizing_value,backgroundsizefield& sf);
//
///**
// * @brief 修改指定背景尺寸场中曲面ID对应的尺寸值
// * @param[in] handler 背景尺寸场指针(需指向有效实例)
// * @param[in] id 要修改的目标曲面ID
// * @param[in] size 要设置的新尺寸值
// * @param[in,out] manager 尺寸场管理器
// * @return Handler 对应背景网格源的基类指针
// */
//[[deprecated("该接口已废弃，请使用setCurveSize/setSurfaceSize/setPartSize替代")]]
// Tiger_API Handler SizingFunction_setSurfaceIDSize(const Handler& handler, const unsigned int& id,
// const double& size,
//                                       SizingManager& manager);
//
///**
// * @brief 修改指定背景尺寸场中曲线ID对应的尺寸值
// * @param[in] handler 背景尺寸场指针(需指向有效实例)
// * @param[in] id 要修改的目标曲线ID
// * @param[in] size 要设置的新尺寸值
// * @param[in,out] manager 尺寸场管理器
// * @return Handler 对应背景网格源的基类指针
// */
//[[deprecated("该接口已废弃，请使用setCurveSize/setSurfaceSize/setPartSize替代")]]
// Tiger_API Handler SizingFunction_setEdgeIDSize(const Handler& handler, const unsigned int& id,
// const double& size,
//                                    SizingManager& manager);
//
///**
// * @brief 获取指定空间位置处的综合尺寸值
// * @param[in] x 查询点的X坐标
// * @param[in] y 查询点的Y坐标
// * @param[in] z 查询点的Z坐标
// * @param[in] manager 尺寸场管理器(包含所有激活的源)
// * @return double 计算得到的综合尺寸值
// * @note 计算过程：
// *       - 综合所有激活源在该点的影响
// *       - 考虑各尺寸源的权重和衰减关系
// *       - 返回最优尺寸建议值
// */
//[[deprecated("该接口已废弃，请使用getSizingValue替代")]]
// Tiger_API double getSizeAtPoint(const double& x, const double& y, const double& z, SizingManager&
// manager);
//
//
///**
// * @brief 将指定背景尺寸场的表面网格导出为VTK格式文件
// * @param[in] obj 目标尺寸场索引号（从0开始计数）
// * @param[in] filePath 输出文件路径（需包含.vtk扩展名）
// * @note 功能特性：
// *       - 保留原始网格拓扑与尺寸场数据
// *       - 方便保持对背景网格的修改
// *       - 导出内容包括：
// *         * 顶点坐标
// *         * 面片连接关系
// *         * 顶点/面片尺寸属性
// */
//[[deprecated("该接口已废弃，请使用exportSizeFieldToVTK替代")]]
// Tiger_API void exportSizefield2vtk(const int& obj, const std::string &filePath);
//
///**
// * @brief 启用尺寸场管理器中的指定源
// * @param[in] obj 要启用的尺寸源索引（从0开始计数）
// * @param[in,out] manager 尺寸场管理器
// */
//[[deprecated("该接口已废弃，请使用enableSizingHandler替代")]]
// Tiger_API void API_Enable_Source(int obj, SizingManager& manager);
//
///**
// * @brief 关闭尺寸场管理器中的指定源
// * @param[in] obj 要关闭的尺寸源索引（从0开始计数）
// * @param[in,out] manager 尺寸场管理器
// */
//[[deprecated("该接口已废弃，请使用disableSizingHandler替代")]]
// Tiger_API void API_Disable_Source(int obj, SizingManager& manager);
//
///**
// * @brief 查询尺寸场管理器中的指定源是否有效
// * @param[in] obj 要查询的尺寸源索引（从0开始计数）
// * @param[in,out] manager 尺寸场管理器
// */
//[[deprecated("该接口已废弃，请使用querySizingHandlerValid替代")]]
// Tiger_API bool API_Query_Source_Validity(int obj, SizingManager& manager);
//
//
//  }
//}
