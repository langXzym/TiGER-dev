#pragma once

#include <thread>
#include <cmath>

namespace TiGER {

/**
 * @brief 多线程执行for循环[start, end)
 * @param[in] start 起点
 * @param[in] end 终点
 * @param[in] func 循环内操作
 * @param[in] minParallel 执行并行操作的最小值
 * @return bool 是否执行并行
 * @warning std::cout输出时需要手动加锁
 * @example
 * std::mutex critical;
 * TiGER::parallelFor(0, 10000, [&] (int i) {
 *     std::lock_guard<std::mutex> lock(critical);
 *     std::cout << i << std::endl;
 * }, 1000ull);
 */
template <typename T, typename F>
static bool parallelFor(T start, T end, const F &func, size_t minParallel = 10000ull)
{
    // 估计池中的线程数
    const static unsigned nThreadsHint = std::thread::hardware_concurrency();
    const static unsigned nThreads = (nThreadsHint == 0u ? 8u : nThreadsHint);

    // 范围函数的切片大小
    T n = end - start + 1;
    if (n == 0) {
        return false;
    }

    T slice = std::max<T>(std::round((n + 1) / static_cast<double>(nThreads)), 1);
    if (n < minParallel || nThreads <= 1) {
        for (T i = start; i < end; ++i) {
            func(i);
        }
        return false;
    } else {
        const auto &range = [&func](T k1, T k2) {
            for (T k = k1; k < k2; ++k) {
                func(k);
            }
        };

        // 创建池并启动作业
        std::vector<std::thread> pool;
        pool.reserve(nThreads);

        T i1 = start;
        T i2 = std::min(start + slice, end);
        for (unsigned i = 0; i + 1 < nThreads && i1 < end; ++i) {
            pool.emplace_back(range, i1, i2);
            i1 = i2;
            i2 = std::min(i2 + slice, end);
        }
        if (i1 < end) {
            pool.emplace_back(range, i1, end);
        }

        for (std::thread &t : pool) {
            if (t.joinable()) {
                t.join();
            }
        }

        return true;
    }
}
} // namespace TiGER
