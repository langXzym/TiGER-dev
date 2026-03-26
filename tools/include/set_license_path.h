#ifdef ENABLE_TIGER_LICENSE_CHECK
#pragma once

#include "common/definitions.h"

namespace TiGER {

/**
 * @brief 设置TiGER的License文件路径，在使用TiGER函数前优先调用此函数
 * @param[in] path License文件路径
*/
Tiger_API bool setLicensePath(const std::string &path); 

} // namespace  TiGER
#endif
