#pragma once

#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include <algorithm>
#include <string>
#include <vector>

namespace TiGER {

/**
 * @brief 提取路径的各个组成部分
 * @param[in] path 输入路径
 * @param[out] dirName 目录部分（含结尾分隔符）
 * @param[out] baseName 最后一级名称（含扩展名）
 * @param[out] extension 扩展名（含点）
 * @param[out] fileName 文件名（不含扩展名）
 * @return bool 路径是否有效
 */
Tiger_API bool pathInfo(const std::string &path,
                        std::string &dirName,
                        std::string &baseName,
                        std::string &extension,
                        std::string &fileName);

/**
 * @brief 获取指定目录下的所有文件路径
 * @param[in] directory 要扫描的目录路径
 * @param[out] files 用于存储文件路径的字符串向量
 */
Tiger_API void getDirFiles(const std::string &directory, std::vector<std::string> &files);

} // namespace TiGER
