#pragma once

#include "common/definitions.h"

namespace TiGER {
/**
 * @brief dsuPre记录首个在容差内的相同点的下标，如果没有则为-1
 *
 * @param[in] pointsIn 输入的点
 * @param[in] eps 去重的容差
 * @param[out] dsuPre 返回与点长相同的数组
 * @return int 重复点的个数
 */
Tiger_API int detectPointDuplicates(const std::vector<std::array<double, 3>> &pointsIn,
                                    double eps,
                                    std::vector<int> &dsuPre);

}