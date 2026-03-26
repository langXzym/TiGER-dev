#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>

namespace TiGER {

/**
 * @brief 将结构化数组转换为Eigen矩阵
 * @param[in] V 输入向量，每个元素是N维的静态数组
 * @param[out] M 输出矩阵，将被重新调整大小为(V.size() x N)
 * @tparam T 数组元素类型
 * @tparam N 静态数组大小（矩阵列数）
 * @tparam Derived Eigen矩阵的派生类型
 * @throw std::invalid_argument 当输入为空且无法确定输出大小时抛出异常
 * @note 输出矩阵按行存储，每行对应一个数组元素
 */
template <typename T, size_t N, typename Derived>
static void listToMatrix(const std::vector<std::array<T, N>> &V, Eigen::PlainObjectBase<Derived> &M)
{
    const size_t m = V.size();
    if (m == 0) {
        M.resize(Derived::RowsAtCompileTime >= 0 ? Derived::RowsAtCompileTime : 0,
                 Derived::ColsAtCompileTime >= 0 ? Derived::ColsAtCompileTime : 0);
        return;
    }

    if (N <= 0) {
        throw std::runtime_error("invalid input dimension or empty data ");
    }

    const size_t n = N;
    M.resize(m, n);
    Eigen::Map<const Eigen::Matrix<T, Eigen::Dynamic, N, Eigen::RowMajor>> temp(V.data()->data(),
                                                                                m,
                                                                                n);
    M = temp;
}

/**
 * @brief 将二维向量转换为Eigen矩阵，支持填充不足部分
 * @param[in] V 输入二维向量
 * @param[in] n 目标矩阵的列数
 * @param[in] padding 用于填充不足部分的默认值
 * @param[out] M 输出矩阵，将被重新调整大小为(m x n)，其中m是V的行数
 * @tparam T 数组元素类型
 * @tparam Derived Eigen矩阵的派生类型
 * @throws std::invalid_argument 如果任何行的元素数量超过n
 * @note 对于每行元素不足n的情况，使用padding值进行填充
 */
template <typename T, typename Derived>
static void listToMatrix(const std::vector<std::vector<T>> &V,
                         const int n,
                         const T &padding,
                         Eigen::PlainObjectBase<Derived> &M)
{
    const size_t m = V.size();
    M.resize(m, n);

    for (size_t i = 0; i < m; ++i) {
        const auto &row = V[i];
        if (static_cast<int>(row.size()) > n) {
            throw std::invalid_argument(
                "Row " + std::to_string(i) + " has " + std::to_string(row.size()) +
                " elements, which exceeds the specified column size " + std::to_string(n));
        }
        if (!row.empty()) {
            Eigen::Map<const Eigen::Matrix<T, 1, Eigen::Dynamic>> row_map(row.data(), row.size());
            M.row(i).head(row.size()) = row_map;
        }
        if (row.size() < n) {
            M.row(i).tail(n - row.size()).setConstant(padding);
        }
    }
}

/**
 * @brief 将二维向量转换为Eigen矩阵
 * @param[in] V 二维向量（外层是行，内层是列）
 * @param[out] M 输出矩阵，大小自动调整
 * @tparam T 数据类型（如 double、float）
 * @tparam Derived Eigen矩阵的派生类型
 * @note 要求所有行长度相同
 * @warning 二维向量输入如果不是矩形数据，会抛出`std::invalid_argument`
 */
template <typename T = double, typename Derived>
static void listToMatrix(const std::vector<std::vector<T>> &V, Eigen::PlainObjectBase<Derived> &M)
{
    const size_t m = V.size();
    if (m == 0) {
        M.resize(Derived::RowsAtCompileTime >= 0 ? Derived::RowsAtCompileTime : 0,
                 Derived::ColsAtCompileTime >= 0 ? Derived::ColsAtCompileTime : 0);
        return;
    }

    // 检查是否为矩形数据（所有行长度相同）
    const size_t cols = V[0].size();
    for (const auto &row : V) {
        if (row.size() != cols) {
            throw std::invalid_argument("Input is not a rectangular 2D array");
        }
    }

    M.resize(m, cols);
    for (size_t i = 0; i < m; ++i) {
        Eigen::Map<const Eigen::Matrix<T, 1, Eigen::Dynamic>> row_map(V[i].data(), cols);
        M.row(i) = row_map;
    }
}

/**
 * @brief 将一维向量转换为Eigen矩阵（列向量或行向量）
 * @param[in] V 输入一维向量
 * @param[out] M 输出矩阵，将被转换为列向量(mx1)或行向量(1xm)
 * @tparam T 数组元素类型
 * @tparam Derived Eigen矩阵的派生类型
 * @throws std::invalid_argument 如果输入向量为空且无法确定输出形状
 * @note 自动判断输出为列向量或行向量：
 *       - 如果Derived::RowsAtCompileTime==1则输出行向量
 *       - 否则输出列向量
 */
template <typename T, typename Derived>
static void listToMatrix(const std::vector<T> &V, Eigen::PlainObjectBase<Derived> &M)
{
    const size_t m = V.size();

    // 处理空输入的特殊情况
    if (m == 0) {
        if (Derived::ColsAtCompileTime == 1) {
            M.resize(0, 1); // 空列向量
        } else if (Derived::RowsAtCompileTime == 1) {
            M.resize(1, 0); // 空行向量
        } else {
            M.resize(0, 0);
        }
        return;
    }

    if (Derived::RowsAtCompileTime == 1) {
        M.resize(1, m);
        Eigen::Map<const Eigen::Matrix<T, 1, Eigen::Dynamic>> row_map(V.data(), m);
        M.row(0) = row_map;
    } else {
        M.resize(m, 1);
        Eigen::Map<const Eigen::Matrix<T, Eigen::Dynamic, 1>> col_map(V.data(), m);
        M.col(0) = col_map;
    }
}

/**
 * @brief 将展平的一维数组转换为Eigen矩阵
 * @param[in] V 输入向量，按行优先存储的展平数据
 * @param[out] M 输出矩阵，将被重新调整大小为(V.size()/N x N)
 * @tparam N 数据维度（矩阵列数）
 * @tparam T 数组元素类型
 * @tparam Derived Eigen矩阵的派生类型
 * @note 自动计算行数：总元素数 / 维度数
 * @warning 要求输入向量的长度必须是N的整数倍，否则抛出 std::invalid_argument 异常
 * @throws std::invalid_argument 如果输入向量长度不是N的整数倍
 */
template <size_t N, typename T, typename Derived>
static void listToMatrix(const std::vector<T> &V, Eigen::PlainObjectBase<Derived> &M)
{
    if (N <= 0) {
        throw std::invalid_argument("'N' must be positive. Got N = " + std::to_string(N));
    }
    if (V.size() % N != 0) {
        throw std::invalid_argument("Input vector length must be divisible by 'N'. Got length = " +
                                    std::to_string(V.size()) + ", N = " + std::to_string(N));
    }

    const size_t numRows = V.size() / N;
    M.resize(numRows, N);
    Eigen::Map<const Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> temp(
        V.data(),
        numRows,
        N);
    M = temp;
}
} // namespace TiGER
