#pragma once

#include "common/definitions.h"

#include <Eigen/Dense>

namespace TiGER {

/**
 * @brief 将Eigen矩阵转换为结构化的数组列表（通用维度版本）
 * @tparam T 数组元素类型
 * @tparam N 数组的编译期确定维度
 * @tparam Derived Eigen矩阵的派生类型
 * @param[in] M 输入矩阵，类型为Eigen密集矩阵的派生类
 * @param[out] V 输出向量，每个元素是N维的静态数组
 * @throws std::invalid_argument 当矩阵列数与数组维度不匹配时抛出
 * @note 矩阵列数必须严格等于N，适用于需要编译期维度检查的场景
 */
template <typename T, size_t N, typename Derived>
static void matrixToList(const Eigen::DenseBase<Derived> &M, std::vector<std::array<T, N>> &V)
{
    if (M.cols() != static_cast<int>(N)) {
        throw std::invalid_argument("Matrix columns (" + std::to_string(M.cols()) +
                                    ") must match array size (" + std::to_string(N) + ")");
    }
    if (N <= 0) {
        throw std::invalid_argument("Dimension 'N' must be positive. Got " + std::to_string(N));
    }

    const auto rows = M.rows();
    V.resize(M.rows());
    if (rows > 0) {
        Eigen::Map<Eigen::Matrix<T, Eigen::Dynamic, N, Eigen::RowMajor>>(V.front().data(),
                                                                         rows,
                                                                         N) = M;
    }
}

/**
 * @brief 将Eigen矩阵展平为一维数组
 * @param[in] M 输入矩阵，类型为Eigen密集矩阵的派生类
 * @param[out] V 输出向量，按行优先顺序存储矩阵元素
 * @return 无返回值
 * @note 矩阵数据按行优先顺序展开，每行取dim个元素
 * @warning 如果矩阵列数与dim不匹配会抛出运行时错误
 */
template <typename DerivedM>
static void matrixToList(const Eigen::MatrixBase<DerivedM> &M,
                         std::vector<typename DerivedM::Scalar> &V)
{
    V.resize(M.size());
    if (M.size() > 0) {
        if (DerivedM::IsRowMajor) {
            Eigen::Map<Eigen::Matrix<typename DerivedM::Scalar, 1, Eigen::Dynamic>>(V.data(),
                                                                                    M.size()) =
                Eigen::Map<const Eigen::Matrix<typename DerivedM::Scalar, 1, Eigen::Dynamic>>(
                    M.derived().data(),
                    M.size());
        } else {
            // 列优先矩阵需要转置
            Eigen::Map<Eigen::Matrix<typename DerivedM::Scalar, Eigen::Dynamic, 1>>(V.data(),
                                                                                    M.size()) =
                Eigen::Matrix<typename DerivedM::Scalar, Eigen::Dynamic, 1>::Map(M.derived().data(),
                                                                                 M.size());
        }
    }
}

/**
 * @brief 将Eigen矩阵转换为二维向量
 * @param[in] M 输入矩阵
 * @param[out] V 输出二维向量（外层是行，内层是列）
 * @tparam DerivedM Eigen矩阵的派生类型
 * @note 保持行优先顺序
 */
template <typename DerivedM>
static void matrixToList(const Eigen::DenseBase<DerivedM> &M,
                         std::vector<std::vector<typename DerivedM::Scalar>> &V)
{
    using Scalar = typename DerivedM::Scalar;
    V.resize(M.rows());

    for (Eigen::Index i = 0; i < M.rows(); ++i) {
        V[i].resize(M.cols());
        Eigen::Map<Eigen::Matrix<Scalar, 1, Eigen::Dynamic>>(V[i].data(), M.cols()) = M.row(i);
    }
}

} // namespace TiGER
