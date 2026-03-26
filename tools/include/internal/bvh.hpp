#pragma once

#include "common/definitions.h"
#include "tools_utils.hpp"
//
#include <Eigen/Dense>
#include <algorithm>
#include <bitset>
#include <limits>
#include <numeric>
#include <memory>

namespace TiGER {

class Tiger_INTERNAL BVH {
public:
    using MatrixXd = Eigen::MatrixXd;
    using MatrixXi = Eigen::MatrixXi;
    using Vector3d = Eigen::Vector3d;
    using u64 = uint64_t;

    explicit BVH() {}
    explicit BVH(const MatrixXd &vertices, const MatrixXi &faces) { init(vertices, faces); }

    void init(const MatrixXd &vertices, const MatrixXi &faces)
    {
        V_ = vertices;
        F_ = faces;
        if (F_.rows() == 0) {
            return;
        }

        // 计算场景的整体AABB
        Vector3d sceneMin = V_.row(0);
        Vector3d sceneMax = V_.row(0);
        for (int i = 0; i < V_.rows(); ++i) {
            sceneMin = sceneMin.cwiseMin(V_.row(i).transpose());
            sceneMax = sceneMax.cwiseMax(V_.row(i).transpose());
        }

        // 计算所有三角形的 AABB 和 Morton 码
        std::vector<Vector3d> mins(F_.rows());
        std::vector<Vector3d> maxs(F_.rows());
        std::vector<double> areas(F_.rows());
        std::vector<u64> mortonCodes(F_.rows());
        std::vector<int> indices(F_.rows());
        for (int i = 0; i < F_.rows(); ++i) {
            Vector3d v0 = V_.row(F_(i, 0));
            Vector3d v1 = V_.row(F_(i, 1));
            Vector3d v2 = V_.row(F_(i, 2));
            mins[i] = v0.cwiseMin(v1).cwiseMin(v2);
            maxs[i] = v0.cwiseMax(v1).cwiseMax(v2);

            // 计算三角形面积
            Vector3d edge1 = v1 - v0;
            Vector3d edge2 = v2 - v0;
            areas[i] = edge1.cross(edge2).norm() / 2.0;

            // 计算三角形的中心点用于Morton码
            Vector3d center = (v0 + v1 + v2) / 3.0;
            mortonCodes[i] = computeMortonCode(center, sceneMin, sceneMax);

            indices[i] = i;
        }

        // 根据Morton码排序三角形
        std::sort(indices.begin(), indices.end(), [&](int a, int b) {
            return mortonCodes[a] < mortonCodes[b];
        });

        // 使用Morton码优化的BVH构建
        root_ = buildBVHWithMorton(indices, mins, maxs, areas, mortonCodes, 0, indices.size() - 1);
    }

    void query(const Vector3d &point, int &closestIdx, double &distance, Vector3d &baryOut) const
    {
        if (!root_) {
            return;
        }

        queryNearestTriangle(point, closestIdx, distance, baryOut);
    }

protected:
    struct Node {
        Vector3d min;
        Vector3d max;
        std::unique_ptr<Node> left;
        std::unique_ptr<Node> right;
        std::vector<int> triangles;

        Node() = default;
        Node(const Vector3d &min, const Vector3d &max)
            : min(min)
            , max(max)
            , left(nullptr)
            , right(nullptr)
        {}
    };

    Eigen::MatrixXd V_;
    Eigen::MatrixXi F_;
    std::unique_ptr<Node> root_;

    /**
     * @brief 基于Morton码的BVH构建（LBVH - Linear BVH）
     */
    std::unique_ptr<Node> buildBVHWithMorton(const std::vector<int> &indices,
                                             const std::vector<Vector3d> &mins,
                                             const std::vector<Vector3d> &maxs,
                                             const std::vector<double> &areas,
                                             const std::vector<u64> &mortonCodes,
                                             int first,
                                             int last)
    {
        if (first > last) {
            return nullptr;
        }

        // 计算当前节点包含的所有三角形的AABB
        Vector3d nodeMin = mins[indices[first]];
        Vector3d nodeMax = maxs[indices[first]];
        for (int i = first + 1; i <= last; ++i) {
            int idx = indices[i];
            nodeMin = nodeMin.cwiseMin(mins[idx]);
            nodeMax = nodeMax.cwiseMax(maxs[idx]);
        }

        // 如果是小叶子节点，直接创建
        if (last - first + 1 <= 4) {
            auto node = std::make_unique<Node>(nodeMin, nodeMax);
            for (int i = first; i <= last; ++i) {
                node->triangles.emplace_back(indices[i]);
            }
            return node;
        }

        // 找到Morton码的分割点
        int split = findSplit(indices, mortonCodes, first, last);

        // 递归构建左右子树
        auto left = buildBVHWithMorton(indices, mins, maxs, areas, mortonCodes, first, split);
        auto right = buildBVHWithMorton(indices, mins, maxs, areas, mortonCodes, split + 1, last);

        auto node = std::make_unique<Node>(nodeMin, nodeMax);
        node->left = std::move(left);
        node->right = std::move(right);
        return node;
    }

    /**
     * @brief 可选的混合构建方法：在高层使用Morton码，在底层使用SAH
     */
    std::unique_ptr<Node> buildHybridBVH(std::vector<int> &indices,
                                         const std::vector<Vector3d> &mins,
                                         const std::vector<Vector3d> &maxs,
                                         const std::vector<double> &areas,
                                         const std::vector<u64> &mortonCodes,
                                         int depth)
    {
        if (indices.empty()) {
            return nullptr;
        }

        // 计算当前节点的AABB
        Vector3d nodeMin = mins[indices[0]];
        Vector3d nodeMax = maxs[indices[0]];
        for (int idx : indices) {
            nodeMin = nodeMin.cwiseMin(mins[idx]);
            nodeMax = nodeMax.cwiseMax(maxs[idx]);
        }

        // 在深层或小节点使用SAH，在浅层使用Morton码
        if (depth > 5 || indices.size() <= 8) {
            return buildBVHWithSAH(indices, mins, maxs, areas, depth);
        }

        // 使用Morton码排序
        std::sort(indices.begin(), indices.end(), [&](int a, int b) {
            return mortonCodes[a] < mortonCodes[b];
        });

        // 简单中位数分割
        auto mid = indices.begin() + indices.size() / 2;
        std::vector<int> leftIndices(indices.begin(), mid);
        std::vector<int> rightIndices(mid, indices.end());

        auto left = buildHybridBVH(leftIndices, mins, maxs, areas, mortonCodes, depth + 1);
        auto right = buildHybridBVH(rightIndices, mins, maxs, areas, mortonCodes, depth + 1);

        auto node = std::make_unique<Node>(nodeMin, nodeMax);
        node->left = std::move(left);
        node->right = std::move(right);
        return node;
    }

    /**
     * @brief SAH优化的BVH构建（用于混合方法）
     */
    std::unique_ptr<Node> buildBVHWithSAH(std::vector<int> &indices,
                                          const std::vector<Vector3d> &mins,
                                          const std::vector<Vector3d> &maxs,
                                          const std::vector<double> &areas,
                                          int depth)
    {
        if (indices.empty()) {
            return nullptr;
        }

        if (indices.size() <= 2) {
            Vector3d nodeMin = mins[indices[0]];
            Vector3d nodeMax = maxs[indices[0]];
            for (int idx : indices) {
                nodeMin = nodeMin.cwiseMin(mins[idx]);
                nodeMax = nodeMax.cwiseMax(maxs[idx]);
            }

            auto node = std::make_unique<Node>(nodeMin, nodeMax);
            node->triangles = indices;
            return node;
        }

        Vector3d nodeMin = mins[indices[0]];
        Vector3d nodeMax = maxs[indices[0]];
        for (int idx : indices) {
            nodeMin = nodeMin.cwiseMin(mins[idx]);
            nodeMax = nodeMax.cwiseMax(maxs[idx]);
        }

        // SAH分割优化（与之前相同）
        int bestAxis = -1;
        int bestSplit = -1;
        double bestCost = std::numeric_limits<double>::max();

        for (int axis = 0; axis < 3; ++axis) {
            std::sort(indices.begin(), indices.end(), [&](int a, int b) {
                return (mins[a][axis] + maxs[a][axis]) * 0.5 <
                       (mins[b][axis] + maxs[b][axis]) * 0.5;
            });

            std::vector<Vector3d> prefixMin(indices.size());
            std::vector<Vector3d> prefixMax(indices.size());
            std::vector<Vector3d> suffixMin(indices.size());
            std::vector<Vector3d> suffixMax(indices.size());

            prefixMin[0] = mins[indices[0]];
            prefixMax[0] = maxs[indices[0]];
            for (size_t i = 1; i < indices.size(); ++i) {
                prefixMin[i] = prefixMin[i - 1].cwiseMin(mins[indices[i]]);
                prefixMax[i] = prefixMax[i - 1].cwiseMax(maxs[indices[i]]);
            }

            suffixMin.back() = mins[indices.back()];
            suffixMax.back() = maxs[indices.back()];
            for (int i = static_cast<int>(indices.size()) - 2; i >= 0; --i) {
                suffixMin[i] = suffixMin[i + 1].cwiseMin(mins[indices[i]]);
                suffixMax[i] = suffixMax[i + 1].cwiseMax(maxs[indices[i]]);
            }

            for (size_t i = 1; i < indices.size(); ++i) {
                double leftArea = computeSurfaceArea(prefixMin[i - 1], prefixMax[i - 1]);
                double rightArea = computeSurfaceArea(suffixMin[i], suffixMax[i]);
                double cost = 0.125 + (leftArea * i + rightArea * (indices.size() - i)) /
                                          computeSurfaceArea(nodeMin, nodeMax);

                if (cost < bestCost) {
                    bestCost = cost;
                    bestAxis = axis;
                    bestSplit = i;
                }
            }
        }

        if (bestAxis == -1 || bestCost >= indices.size()) {
            auto node = std::make_unique<Node>(nodeMin, nodeMax);
            node->triangles = indices;
            return node;
        }

        std::sort(indices.begin(), indices.end(), [&](int a, int b) {
            return (mins[a][bestAxis] + maxs[a][bestAxis]) * 0.5 <
                   (mins[b][bestAxis] + maxs[b][bestAxis]) * 0.5;
        });

        std::vector<int> leftIndices(indices.begin(), indices.begin() + bestSplit);
        std::vector<int> rightIndices(indices.begin() + bestSplit, indices.end());

        auto left = buildBVHWithSAH(leftIndices, mins, maxs, areas, depth + 1);
        auto right = buildBVHWithSAH(rightIndices, mins, maxs, areas, depth + 1);

        auto node = std::make_unique<Node>(nodeMin, nodeMax);
        node->left = std::move(left);
        node->right = std::move(right);
        return node;
    }

private:
    /**
     * @brief 计算Morton码（Z-order曲线）
     * @param point 点的坐标
     * @param sceneMin 场景AABB最小值
     * @param sceneMax 场景AABB最大值
     * @return 64位Morton码
     */
    u64 computeMortonCode(const Vector3d &point,
                          const Vector3d &sceneMin,
                          const Vector3d &sceneMax) const
    {
        // 将点坐标归一化到[0, 1]范围
        Vector3d normalized = (point - sceneMin).cwiseQuotient(sceneMax - sceneMin);

        // 限制在[0, 1]范围内
        normalized = normalized.cwiseMax(Vector3d(0, 0, 0)).cwiseMin(Vector3d(1, 1, 1));

        // 扩展到21位精度（63位Morton码，每个坐标21位）
        u64 x = static_cast<u64>(normalized.x() * ((1ULL << 21) - 1));
        u64 y = static_cast<u64>(normalized.y() * ((1ULL << 21) - 1));
        u64 z = static_cast<u64>(normalized.z() * ((1ULL << 21) - 1));

        // 计算Morton码
        return expandBits(x) | (expandBits(y) << 1) | (expandBits(z) << 2);
    }

    /**
     * @brief 扩展位（将21位扩展到63位，每隔2位插入一个0）
     */
    u64 expandBits(u64 v) const
    {
        v = (v * 0x0000000100000001ULL) & 0xFFFF00000000FFFFULL;
        v = (v * 0x0000000000010001ULL) & 0x00FF0000FF0000FFULL;
        v = (v * 0x0000000000000101ULL) & 0xF00F00F00F00F00FULL;
        v = (v * 0x0000000000000011ULL) & 0x30C30C30C30C30C3ULL;
        v = (v * 0x0000000000000005ULL) & 0x9249249249249249ULL;
        return v;
    }

    /**
     * @brief 计算最高不同位（用于Morton码分割）
     */
    int findSplit(const std::vector<int> &indices,
                  const std::vector<u64> &mortonCodes,
                  int first,
                  int last) const
    {
        if (first == last) {
            return first;
        }

        u64 firstCode = mortonCodes[indices[first]];
        u64 lastCode = mortonCodes[indices[last]];

        // 如果最高位相同，需要找到分割点
        if (firstCode == lastCode) {
            return (first + last) >> 1;
        }

        // 计算最高不同位
        int commonPrefix = TiGER::bitwiseClzll(firstCode ^ lastCode);
        int split = first;
        int step = last - first;

        do {
            step = (step + 1) >> 1;
            int newSplit = split + step;

            if (newSplit < last) {
                u64 splitCode = mortonCodes[indices[newSplit]];
                int splitPrefix = TiGER::bitwiseClzll(firstCode ^ splitCode);
                if (splitPrefix > commonPrefix) {
                    split = newSplit;
                }
            }
        } while (step > 1);

        return split;
    }

    double computeSurfaceArea(const Vector3d &min, const Vector3d &max) const
    {
        Vector3d extent = max - min;
        return 2.0 * (extent.x() * extent.y() + extent.x() * extent.z() + extent.y() * extent.z());
    }

    // 以下辅助函数保持不变...
    double pointToAABB2(const Vector3d &point, const Vector3d &min, const Vector3d &max) const
    {
        double dist2 = 0.0;

        for (int i = 0; i < 3; ++i) {
            if (point[i] < min[i]) {
                double d = min[i] - point[i];
                dist2 += d * d;
            } else if (point[i] > max[i]) {
                double d = point[i] - max[i];
                dist2 += d * d;
            }
        }

        return dist2;
    }

    Vector3d closestPointTriangle(const Vector3d &p,
                                  const Vector3d &a,
                                  const Vector3d &b,
                                  const Vector3d &c,
                                  Vector3d &baryOut) const
    {
        auto dot = [&](const Vector3d &a, const Vector3d &b) -> double { return a.dot(b); };

        Vector3d ab = b - a;
        Vector3d ac = c - a;
        Vector3d ap = p - a;
        double d1 = dot(ab, ap);
        double d2 = dot(ac, ap);

        if (d1 <= 0.0 && d2 <= 0.0) {
            baryOut = Vector3d(1, 0, 0);
            return a;
        }

        Vector3d bp = p - b;
        double d3 = dot(ab, bp);
        double d4 = dot(ac, bp);
        if (d3 >= 0.0 && d4 <= d3) {
            baryOut = Vector3d(0, 1, 0);
            return b;
        }

        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
            double v = d1 / (d1 - d3);
            baryOut = Vector3d(1 - v, v, 0);
            return a + v * ab;
        }

        Vector3d cp = p - c;
        double d5 = dot(ab, cp);
        double d6 = dot(ac, cp);
        if (d6 >= 0.0 && d5 <= d6) {
            baryOut = Vector3d(0, 0, 1);
            return c;
        }

        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
            double w = d2 / (d2 - d6);
            baryOut = Vector3d(1 - w, 0, w);
            return a + w * ac;
        }

        double va = d3 * d6 - d5 * d4;
        if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
            double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            baryOut = Vector3d(0, 1 - w, w);
            return b + w * (c - b);
        }

        double denom = 1.0 / (va + vb + vc);
        double v = vb * denom;
        double w = vc * denom;
        baryOut = Vector3d(1.0 - v - w, v, w);
        return a + ab * v + ac * w;
    };

    double pointToTriangle(const Vector3d &point, int idx, Vector3d &baryOut) const
    {
        const Vector3d &v0 = V_.row(F_(idx, 0)).transpose();
        const Vector3d &v1 = V_.row(F_(idx, 1)).transpose();
        const Vector3d &v2 = V_.row(F_(idx, 2)).transpose();
        Vector3d closest = closestPointTriangle(point, v0, v1, v2, baryOut);
        return (point - closest).norm();
    }

    void queryNearestTriangle(const Vector3d &point,
                              int &closestIdx,
                              double &distance,
                              Vector3d &baryOut) const
    {

        if (!root_) {
            return;
        }

        closestIdx = -1;
        double minDistSquared = std::numeric_limits<double>::max();
        baryOut = Vector3d::Zero();

        std::vector<Node *> stack;
        stack.reserve(128);
        stack.emplace_back(root_.get());

        // 提前终止阈值：如果距离已经很近，可以提前终止
        const double earlyExitThreshold = 1e-6;
        const double earlyExitThresholdSquared = earlyExitThreshold * earlyExitThreshold;

        while (!stack.empty()) {
            Node *node = stack.back();
            stack.pop_back();

            double boxDistSquared = pointToAABB2(point, node->min, node->max);
            if (boxDistSquared >= minDistSquared) {
                continue;
            }

            if (!node->left && !node->right) {
                for (int idx : node->triangles) {
                    Vector3d currentBary;
                    double dist = pointToTriangle(point, idx, currentBary);
                    double distSquared = dist * dist;

                    if (distSquared < minDistSquared) {
                        minDistSquared = distSquared;
                        closestIdx = idx;
                        baryOut = currentBary;
                        distance = dist;

                        // 提前终止：如果距离非常近，直接返回
                        if (minDistSquared <= earlyExitThresholdSquared) {
                            return;
                        }
                    }
                }
                continue;
            }

            double leftDistSquared = node->left
                                       ? pointToAABB2(point, node->left->min, node->left->max)
                                       : std::numeric_limits<double>::max();

            double rightDistSquared = node->right
                                        ? pointToAABB2(point, node->right->min, node->right->max)
                                        : std::numeric_limits<double>::max();

            if (leftDistSquared < rightDistSquared) {
                if (rightDistSquared < minDistSquared) {
                    stack.emplace_back(node->right.get());
                }
                if (leftDistSquared < minDistSquared) {
                    stack.emplace_back(node->left.get());
                }
            } else {
                if (leftDistSquared < minDistSquared) {
                    stack.emplace_back(node->left.get());
                }
                if (rightDistSquared < minDistSquared) {
                    stack.emplace_back(node->right.get());
                }
            }
        }

        if (closestIdx != -1) {
            distance = std::sqrt(minDistSquared);
        }
    }
};

class Tiger_INTERNAL LBVH {
public:
    using MatrixXd = Eigen::MatrixXd;
    using MatrixXi = Eigen::MatrixXi;
    using Vector3d = Eigen::Vector3d;

    explicit LBVH() {}
    explicit LBVH(const MatrixXd &vertices, const MatrixXi &faces) { init(vertices, faces); }

    void init(const MatrixXd &vertices, const MatrixXi &faces)
    {
        V_ = vertices;
        F_ = faces;
        if (F_.rows() == 0) {
            return;
        }

        buildLBVH();
    }

    // 查询函数
    void query(const Vector3d &point, int &closestIdx, double &distance, Vector3d &baryOut) const
    {
        if (nodes_.empty()) {
            return;
        }

        closestIdx = -1;
        double minDistSquared = std::numeric_limits<double>::max();
        baryOut = Vector3d::Zero();

        std::vector<int> stack;
        stack.reserve(64);
        stack.emplace_back(0); // 根节点索引

        while (!stack.empty()) {
            int nodeIdx = stack.back();
            stack.pop_back();
            const CompactNode &node = nodes_[nodeIdx];

            double boxDistSquared = pointToAABB2(point, node.min, node.max);
            if (boxDistSquared >= minDistSquared) {
                continue;
            }

            if (node.triangleCount > 0) {
                // 叶子节点：检查所有三角形
                for (int i = 0; i < node.triangleCount; ++i) {
                    int triIdx = triangleIndices_[node.triangleStart + i];
                    Vector3d currentBary;
                    double dist = pointToTriangle(point, triIdx, currentBary);
                    double distSquared = dist * dist;

                    if (distSquared < minDistSquared) {
                        minDistSquared = distSquared;
                        closestIdx = triIdx;
                        baryOut = currentBary;
                        distance = dist;
                    }
                }
            } else {
                // 内部节点：按距离排序入栈
                if (node.leftChild != -1) {
                    const CompactNode &leftNode = nodes_[node.leftChild];
                    double leftDistSquared = pointToAABB2(point, leftNode.min, leftNode.max);
                    if (leftDistSquared < minDistSquared) {
                        stack.emplace_back(node.leftChild);
                    }
                }

                if (node.rightChild != -1) {
                    const CompactNode &rightNode = nodes_[node.rightChild];
                    double rightDistSquared = pointToAABB2(point, rightNode.min, rightNode.max);
                    if (rightDistSquared < minDistSquared) {
                        stack.emplace_back(node.rightChild);
                    }
                }
            }
        }

        if (closestIdx != -1) {
            distance = std::sqrt(minDistSquared);
        }
    }

private:
    // 紧凑节点结构
    struct CompactNode {
        Vector3d min;
        Vector3d max;
        int32_t leftChild = -1;     // 子节点索引
        int32_t rightChild = -1;
        int32_t triangleStart = -1; // 三角形起始索引
        int16_t triangleCount = 0;  // 三角形数量
        int16_t padding = 0;        // 对齐填充

        CompactNode() = default;
        CompactNode(const Vector3d &min, const Vector3d &max)
            : min(min)
            , max(max)
        {}
    };

    // 构建过程中的临时节点
    struct BuildNode {
        Vector3d min;
        Vector3d max;
        std::unique_ptr<BuildNode> left;
        std::unique_ptr<BuildNode> right;
        std::vector<int> triangles;
        int firstPrim = 0;
        int primCount = 0;

        BuildNode() = default;
        BuildNode(const Vector3d &min, const Vector3d &max)
            : min(min)
            , max(max)
        {}
    };

    Eigen::MatrixXd V_;
    Eigen::MatrixXi F_;
    std::vector<CompactNode> nodes_;
    std::vector<int> triangleIndices_;

    void buildLBVH()
    {
        // 步骤1：计算所有三角形的AABB和Morton码
        std::vector<AABBInfo> primitives(F_.rows());
        computePrimitiveInfo(primitives);

        // 步骤2：根据Morton码排序图元
        std::vector<int> sortedIndices(F_.rows());
        sortPrimitivesByMorton(primitives, sortedIndices);

        // 步骤3：递归构建层次结构
        auto root = buildHierarchy(sortedIndices, primitives, 0, F_.rows() - 1);

        // 步骤4：展平为线性存储
        nodes_.reserve(F_.rows() * 2); // 预分配空间
        triangleIndices_.reserve(F_.rows());
        flattenBVH(root.get());
    }

    struct AABBInfo {
        Vector3d min;
        Vector3d max;
        Vector3d center;
        uint64_t mortonCode;

        AABBInfo() = default;
        AABBInfo(const Vector3d &min, const Vector3d &max, const Vector3d &center)
            : min(min)
            , max(max)
            , center(center)
        {}
    };

    void computePrimitiveInfo(std::vector<AABBInfo> &primitives)
    {
        // 计算场景整体AABB
        Vector3d sceneMin = V_.row(0);
        Vector3d sceneMax = V_.row(0);
        for (int i = 0; i < V_.rows(); ++i) {
            sceneMin = sceneMin.cwiseMin(V_.row(i).transpose());
            sceneMax = sceneMax.cwiseMax(V_.row(i).transpose());
        }

        // 计算每个三角形的信息
        for (int i = 0; i < F_.rows(); ++i) {
            Vector3d v0 = V_.row(F_(i, 0));
            Vector3d v1 = V_.row(F_(i, 1));
            Vector3d v2 = V_.row(F_(i, 2));

            Vector3d min = v0.cwiseMin(v1).cwiseMin(v2);
            Vector3d max = v0.cwiseMax(v1).cwiseMax(v2);
            Vector3d center = (v0 + v1 + v2) / 3.0;

            primitives[i] = AABBInfo(min, max, center);
            primitives[i].mortonCode = computeMortonCode(center, sceneMin, sceneMax);
        }
    }

    void sortPrimitivesByMorton(const std::vector<AABBInfo> &primitives,
                                std::vector<int> &sortedIndices)
    {
        // 初始化索引
        std::iota(sortedIndices.begin(), sortedIndices.end(), 0);

        // 根据Morton码排序
        std::sort(sortedIndices.begin(), sortedIndices.end(), [&](int a, int b) {
            return primitives[a].mortonCode < primitives[b].mortonCode;
        });
    }

    std::unique_ptr<BuildNode> buildHierarchy(const std::vector<int> &sortedIndices,
                                              const std::vector<AABBInfo> &primitives,
                                              int start,
                                              int end)
    {
        if (start > end) {
            return nullptr;
        }

        // 计算当前节点的AABB
        Vector3d nodeMin = primitives[sortedIndices[start]].min;
        Vector3d nodeMax = primitives[sortedIndices[start]].max;
        for (int i = start + 1; i <= end; ++i) {
            int idx = sortedIndices[i];
            nodeMin = nodeMin.cwiseMin(primitives[idx].min);
            nodeMax = nodeMax.cwiseMax(primitives[idx].max);
        }

        auto node = std::make_unique<BuildNode>(nodeMin, nodeMax);
        node->firstPrim = start;
        node->primCount = end - start + 1;

        // 如果是叶子节点
        if (node->primCount <= 4) {
            for (int i = start; i <= end; ++i) {
                node->triangles.emplace_back(sortedIndices[i]);
            }
            return node;
        }

        // 找到Morton码的分割点
        int split = findMortonSplit(sortedIndices, primitives, start, end);

        // 递归构建子树
        node->left = buildHierarchy(sortedIndices, primitives, start, split);
        node->right = buildHierarchy(sortedIndices, primitives, split + 1, end);

        return node;
    }

    int bitwise_clzll(uint64_t x)
    {
        if (x == 0) {
            return 64;
        }

        // 通过位操作传播最高有效位到所有低位
        x |= (x >> 1);
        x |= (x >> 2);
        x |= (x >> 4);
        x |= (x >> 8);
        x |= (x >> 16);
        x |= (x >> 32);

        // 计算设置位的总数
        x -= (x >> 1) & 0x5555555555555555ULL;
        x = (x & 0x3333333333333333ULL) + ((x >> 2) & 0x3333333333333333ULL);
        x = (x + (x >> 4)) & 0x0F0F0F0F0F0F0F0FULL;
        x += x >> 8;
        x += x >> 16;
        x += x >> 32;

        return 63 - (x & 0x7F);
    }

    int findMortonSplit(const std::vector<int> &sortedIndices,
                        const std::vector<AABBInfo> &primitives,
                        int start,
                        int end) const
    {
        if (start == end) {
            return start;
        }

        uint64_t firstCode = primitives[sortedIndices[start]].mortonCode;
        uint64_t lastCode = primitives[sortedIndices[end]].mortonCode;

        // 如果Morton码相同，使用中位数分割
        if (firstCode == lastCode) {
            return (start + end) >> 1;
        }

        // 找到最高不同位
        int commonPrefix = TiGER::bitwiseClzll(firstCode ^ lastCode);

        // 二分查找分割点
        int split = start;
        int step = end - start;

        do {
            step = (step + 1) >> 1;
            int newSplit = split + step;

            if (newSplit < end) {
                uint64_t splitCode = primitives[sortedIndices[newSplit]].mortonCode;
                int splitPrefix = TiGER::bitwiseClzll(firstCode ^ splitCode);
                if (splitPrefix > commonPrefix) {
                    split = newSplit;
                }
            }
        } while (step > 1);

        return split;
    }

    int flattenBVH(const BuildNode *node)
    {
        if (!node) {
            return -1;
        }

        CompactNode compactNode(node->min, node->max);
        int currentIndex = nodes_.size();
        nodes_.emplace_back(compactNode);

        // 如果是叶子节点
        if (!node->left && !node->right) {
            nodes_[currentIndex].triangleStart = triangleIndices_.size();
            nodes_[currentIndex].triangleCount = node->triangles.size();

            for (int triIdx : node->triangles) {
                triangleIndices_.emplace_back(triIdx);
            }

            nodes_[currentIndex].leftChild = -1;
            nodes_[currentIndex].rightChild = -1;
        } else {
            // 内部节点：先添加占位符，递归处理子节点后再更新
            nodes_[currentIndex].triangleCount = 0;
            nodes_[currentIndex].triangleStart = -1;

            // 递归处理子节点
            int leftChild = flattenBVH(node->left.get());
            int rightChild = flattenBVH(node->right.get());

            // 更新子节点指针
            nodes_[currentIndex].leftChild = leftChild;
            nodes_[currentIndex].rightChild = rightChild;
        }

        return currentIndex;
    }

    // Morton码相关函数（保持与之前相同）
    uint64_t computeMortonCode(const Vector3d &point,
                               const Vector3d &sceneMin,
                               const Vector3d &sceneMax) const
    {
        Vector3d normalized = (point - sceneMin).cwiseQuotient(sceneMax - sceneMin);
        normalized = normalized.cwiseMax(Vector3d(0, 0, 0)).cwiseMin(Vector3d(1, 1, 1));

        uint64_t x = static_cast<uint64_t>(normalized.x() * ((1ULL << 21) - 1));
        uint64_t y = static_cast<uint64_t>(normalized.y() * ((1ULL << 21) - 1));
        uint64_t z = static_cast<uint64_t>(normalized.z() * ((1ULL << 21) - 1));

        return expandBits(x) | (expandBits(y) << 1) | (expandBits(z) << 2);
    }

    uint64_t expandBits(uint64_t v) const
    {
        v = (v * 0x0000000100000001ULL) & 0xFFFF00000000FFFFULL;
        v = (v * 0x0000000000010001ULL) & 0x00FF0000FF0000FFULL;
        v = (v * 0x0000000000000101ULL) & 0xF00F00F00F00F00FULL;
        v = (v * 0x0000000000000011ULL) & 0x30C30C30C30C30C3ULL;
        v = (v * 0x0000000000000005ULL) & 0x9249249249249249ULL;
        return v;
    }

    // 距离计算函数（保持与之前相同）
    double pointToAABB2(const Vector3d &point, const Vector3d &min, const Vector3d &max) const
    {
        double dist2 = 0.0;
        for (int i = 0; i < 3; ++i) {
            if (point[i] < min[i]) {
                double d = min[i] - point[i];
                dist2 += d * d;
            } else if (point[i] > max[i]) {
                double d = point[i] - max[i];
                dist2 += d * d;
            }
        }
        return dist2;
    }

    double pointToTriangle(const Vector3d &point, int idx, Vector3d &baryOut) const
    {
        const Vector3d &v0 = V_.row(F_(idx, 0)).transpose();
        const Vector3d &v1 = V_.row(F_(idx, 1)).transpose();
        const Vector3d &v2 = V_.row(F_(idx, 2)).transpose();
        Vector3d closest = closestPointTriangle(point, v0, v1, v2, baryOut);
        return (point - closest).norm();
    }

    Vector3d closestPointTriangle(const Vector3d &p,
                                  const Vector3d &a,
                                  const Vector3d &b,
                                  const Vector3d &c,
                                  Vector3d &baryOut) const
    {
        // 保持与之前相同的实现
        auto dot = [&](const Vector3d &a, const Vector3d &b) -> double { return a.dot(b); };

        Vector3d ab = b - a;
        Vector3d ac = c - a;
        Vector3d ap = p - a;
        double d1 = dot(ab, ap);
        double d2 = dot(ac, ap);

        if (d1 <= 0.0 && d2 <= 0.0) {
            baryOut = Vector3d(1, 0, 0);
            return a;
        }

        Vector3d bp = p - b;
        double d3 = dot(ab, bp);
        double d4 = dot(ac, bp);
        if (d3 >= 0.0 && d4 <= d3) {
            baryOut = Vector3d(0, 1, 0);
            return b;
        }

        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
            double v = d1 / (d1 - d3);
            baryOut = Vector3d(1 - v, v, 0);
            return a + v * ab;
        }

        Vector3d cp = p - c;
        double d5 = dot(ab, cp);
        double d6 = dot(ac, cp);
        if (d6 >= 0.0 && d5 <= d6) {
            baryOut = Vector3d(0, 0, 1);
            return c;
        }

        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
            double w = d2 / (d2 - d6);
            baryOut = Vector3d(1 - w, 0, w);
            return a + w * ac;
        }

        double va = d3 * d6 - d5 * d4;
        if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
            double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            baryOut = Vector3d(0, 1 - w, w);
            return b + w * (c - b);
        }

        double denom = 1.0 / (va + vb + vc);
        double v = vb * denom;
        double w = vc * denom;
        baryOut = Vector3d(1.0 - v - w, v, w);
        return a + ab * v + ac * w;
    }
};
} // namespace TiGER