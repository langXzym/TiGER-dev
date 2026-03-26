#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "io_parameters.h"

namespace TiGER {

/**
 * @brief 读取面网格数据
 * @param[in] path 读取文件路径
 * @param[out] lineMesh 存入线网格结构
 * @param[in] type 读取文件的类型
 * @note 目前支持读入vtk/stl/mesh/pls/ply/obj/facet版本文件
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::LineMesh &lineMesh,
                        const TiGER::IOType &type = TiGER::IOType::Default);

/**
 * @brief 读取面网格数据
 * @param[in] path 读取文件路径
 * @param[out] surfMesh 存入面网格结构
 * @param[in] type 读取文件的类型
 * @note 目前支持读入vtk/stl/mesh/pls/ply/obj/facet版本文件
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::SurfaceMesh &surfMesh,
                        const TiGER::IOType &type = TiGER::IOType::Default);

/**
 * @brief 读取体网格数据
 * @param[in] path 读取文件路径
 * @param[out] volMesh 存入体网格结构
 * @param[in] type 读取文件的类型
 * @note 目前仅支持从vtk5.1及以下版本读入
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::VolumeMesh &volMesh,
                        const TiGER::IOType &type = TiGER::IOType::Default);
/**
 * @brief 读取体网格数据
 * @param[in] path 读取文件路径
 * @param[out] surfMesh 存入面网格结构
 * @param[out] volMesh 存入体网格结构
 * @param[in] type 读取文件的类型
 * @param[in] other 额外数据
 * @note 目前仅支持从vtk5.1及以下版本读入
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::SurfaceMesh &surfMesh,
                        TiGER::VolumeMesh &volMesh,
                        const TiGER::IOParameters &args = {},
                        const TiGER::IOType &type = TiGER::IOType::Default);

/**
 * @brief 读取面网格数据
 * @param[in] path 读取文件路径
 * @param[out] lineMesh 存入线网格结构
 * @param[in] type 读取文件的类型
 * @param[in] other 额外数据
 * @note 目前支持读入vtk/stl/mesh/pls/ply/obj/facet版本文件
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::LineMesh &lineMesh,
                        TiGER::ExtraInformatrion &other,
                        const TiGER::IOType &type = TiGER::IOType::Default);

/**
 * @brief 读取面网格数据
 * @param[in] path 读取文件路径
 * @param[out] surfMesh 存入面网格结构
 * @param[in] type 读取文件的类型
 * @param[in] other 额外数据
 * @note 目前支持读入vtk/stl/mesh/pls/ply/obj/facet版本文件
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::SurfaceMesh &surfMesh,
                        TiGER::ExtraInformatrion &other,
                        const TiGER::IOType &type = TiGER::IOType::Default);

/**
 * @brief 读取体网格数据
 * @param[in] path 读取文件路径
 * @param[out] volMesh 存入体网格结构
 * @param[in] type 读取文件的类型
 * @param[in] other 额外数据
 * @note 目前仅支持从vtk5.1及以下版本读入
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::VolumeMesh &volMesh,
                        TiGER::ExtraInformatrion &other,
                        const TiGER::IOType &type = TiGER::IOType::Default);
/**
 * @brief 读取体网格数据
 * @param[in] path 读取文件路径
 * @param[out] surfMesh 存入面网格结构
 * @param[out] volMesh 存入体网格结构
 * @param[in] type 读取文件的类型
 * @param[in] other 额外数据
 * @note 目前仅支持从vtk5.1及以下版本读入
 * @return bool 是否成功
 */
Tiger_API bool readMesh(const std::string &path,
                        TiGER::SurfaceMesh &surfMesh,
                        TiGER::VolumeMesh &volMesh,
                        TiGER::ExtraInformatrion &other,
                        const TiGER::IOType &type = TiGER::IOType::Default);

Tiger_API bool readMesh(const std::string &path,
              std::vector<TiGER::SurfaceMesh> &surfMeshs,
              std::vector<TiGER::VolumeMesh> &volMeshs,
              const TiGER::IOType &type = TiGER::IOType::Default);

/**
 * @brief 写出线网格数据
 * @param[in] path 输出路径
 * @param[in] lineMesh 需要输出的线网格数据
 * @param[in] type 写入文件的类型
 * @note 目前只支持输出vtk格式
 * @return bool 是否成功
 */
Tiger_API bool writeMesh(const std::string &path,
                         const TiGER::LineMesh &lineMesh,
                         const TiGER::IOParameters &args = {});

/**
 * @brief 写出面网格数据
 * @param[in] path 输出路径
 * @param[in] surfMesh 需要输出的面网格数据
 * @param[in] type 写入文件的类型
 * @note 目前只支持输出vtk/obj/mesh/ply/pls/facet
 * @return bool 是否成功
 */
Tiger_API bool writeMesh(const std::string &path,
                         const TiGER::SurfaceMesh &surfMesh,
                         const TiGER::IOParameters &args = {});

/**
 * @brief 写出体网格数据
 * @param[in] path 输出路径
 * @param[in] volMesh 需要输出的体网格数据
 * @param[in] type 写入文件的类型
 * @note 目前只支持输出vtk
 * @return bool 是否成功
 */
Tiger_API bool writeMesh(const std::string &path,
                         const TiGER::VolumeMesh &volMesh,
                         const TiGER::IOParameters &args = {});

/**
 * @brief 写出体网格和面网格数据
 * @param[in] path 输出路径
 * @param[in] surfMesh 需要输出的面网格数据
 * @param[in] volMesh 需要输出的体网格数据
 * @param[in] type 写入文件的类型
 * @note 目前只支持输出vtk
 * @return bool 是否成功
 */
Tiger_API bool writeMesh(const std::string &path,
                         const TiGER::SurfaceMesh &surfMesh,
                         const TiGER::VolumeMesh &volMesh,
                         const TiGER::IOParameters &args = {});

/**
 * @brief 写出多个体网格和面网格数据(仅cgns)
 * @param[in] path 输出路径
 * @param[in] surfMeshs 需要输出的面网格数据
 * @param[in] volMeshs 需要输出的体网格数据
 * @param[in] type 写入文件的类型
 * @note 目前只支持输出vtk
 * @return bool 是否成功
 */
Tiger_API bool writeMesh(const std::string &path,
                         const std::vector<TiGER::SurfaceMesh> &surfMeshs,
                         const std::vector<TiGER::VolumeMesh> &volMeshs,
                         const TiGER::IOParameters &args = {});

/**
 * @brief 写出多个体网格和面网格数据(仅cgns)
 * @param[in] path 输出路径
 * @param[in] surfMeshs 需要输出的面网格数据
 * @param[in] volMeshs 需要输出的体网格数据
 * @param[in] type 写入文件的类型
 * @param[in] name 每个部件的名称
 * @note 目前只支持输出vtk
 * @return bool 是否成功
 */
Tiger_API bool writeMesh(const std::string &path,
                         const std::vector<TiGER::SurfaceMesh> &surfMeshs,
                         const std::vector<TiGER::VolumeMesh> &volMeshs,
                         const TiGER::IOParameters &args = {},
                         const std::vector<std::string> &names = {});

} // namespace TiGER
