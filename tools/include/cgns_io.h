#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"

#include "poly_mesh/Polyhedron.h"

namespace TiGER {

/**
 * @brief 读取.cgns文件中的网格信息
 * @param[in] fileName
 * @param[out] surfMesh 读取的面网格信息
 * @param[out] volMesh 读取的体网格信息s
 * @return bool 是否读取成功
 */
[[deprecated("This function is obsolete. Use newFunction(writeMesh) instead.")]] Tiger_API bool
readCGNS(const std::string &fileName, TiGER::SurfaceMesh &surfMesh, TiGER::VolumeMesh &volMesh);

/**
 * @brief 读取.cgns文件中的流场信息
 * @param[in] fileName 需要读取的.cgns⽂件路径
 * @param[out] pressure 读取的压力信息
 * @param[out] mach 读取的马赫信息
 * @param[out] temperature 读取的温度信息
 * @param[out] density 读取的密度信息
 * @return bool 是否读取成功
 */
Tiger_API bool readCGNS(const std::string &fileName,
                        std::vector<double> &pressure,
                        std::vector<double> &mach,
                        std::vector<double> &temperature,
                        std::vector<double> &density);

/**
 * @brief 将面网格信息写入.cgns文件中（包含边界条件）
 * @param[in] fileName 需要写入的.cgns文件路径
 * @param[in] surfMesh 需要写入的面网格信息
 * @return bool 是否写入成功
 */
[[deprecated("This function is obsolete. Use newFunction(writeMesh) instead.")]]
Tiger_API bool writeCGNS(const std::string &fileName, const TiGER::SurfaceMesh &surfMesh);

/**
 * @brief 将体网格信息写入.cgns文件中
 * @param[in] fileName 需要写入的.cgns文件路径
 * @param[in] surfMesh 需要写入的面网格信息
 * @param[in] volMesh 需要写入的体网格信息
 * @param[in] isWriteMixedZone 是否采用混合网格写入
 * @return bool 是否写入成功
 */
[[deprecated("This function is obsolete. Use newFunction(writeMesh) instead.")]]
Tiger_API bool writeCGNS(const std::string &fileName,
                         const TiGER::SurfaceMesh &surfMesh,
                         const TiGER::VolumeMesh &volMesh,
                         bool isWriteMixedZone = false);

/**
 * @brief 将多个体网格信息写入.cgns文件中
 * @param[in] fileName 需要写入的.cgns文件路径
 * @param[in] surfMeshs 需要写入的面网格信息
 * @param[in] volMeshs 需要写入的体网格信息
 * @param[in] isWriteMixedZone 是否采用混合网格写入
 * @return bool 是否写入成功
 * @warning 写入的面网格和体网格需要匹配
 */
Tiger_API bool writeCGNS(const std::string &fileName,
                         const std::vector<TiGER::SurfaceMesh> &surfMeshs,
                         const std::vector<TiGER::VolumeMesh> &volMeshs,
                         bool isWriteMixedZone = false);


Tiger_API bool readCGNS(const std::string &path, polyMesh &poly);
Tiger_API bool writeCGNS(const std::string &path, const polyMesh &poly);
} // namespace TiGER
