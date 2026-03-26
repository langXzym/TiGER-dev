#pragma once

#include "common/definitions.h"

#include <Eigen/Dense>
#include <memory>

namespace TiGER {

class Tiger_API IKDTree {
public:
    using Vertex = Eigen::Vector3d;
    struct Result {
        int id = -1;
        double dist;
    };

    IKDTree(double deleteRatioThreshold = 0.5);
    ~IKDTree() = default;

    // 批量构建（替换现有树）
    void build(const std::vector<Vertex> &pts, const std::vector<int> &ids = {});

    // 插入点（动态）
    void insert(const Vertex &v, int id = -1);
    void insert(const std::vector<Vertex> &pts, const std::vector<int> &ids = {});

    // 根据 id 删除（标记删除），如导致子树失效比例过高会触发局部重建
    bool erase(int id);

    // 最近邻（返回第一个找到的最近，若空返回 -1）
    int query(const Vertex &center) const;

    // 半径查询：返回所有 id（>=0）在 radius 内的点（不保证顺序）
    void query(const Vertex &center, double radius, std::vector<int> &result) const;


    // 树大小 / 有效点数
    int size() const;     // 包含已删除
    int validnum() const; // 未删除点数

private:
    struct Node {
        Vertex v;
        int id = -1;
        int axis = 0;
        bool deleted = false;

        // subtree statistics
        int subtreeSize = 1; // including possibly deleted node and children
        int validCount = 1;  // number of non-deleted points in subtree

        // bounding box of subtree
        double minv[3];
        double maxv[3];

        std::unique_ptr<Node> left = nullptr;
        std::unique_ptr<Node> right = nullptr;

        Node()
        {
            for (int i = 0; i < 3; ++i) {
                minv[i] = std::numeric_limits<double>::infinity();
                maxv[i] = -std::numeric_limits<double>::infinity();
            }
        }
    };

    std::unique_ptr<Node> root_;
    double deleteRatioThreshold_; // 当 valid_count/subtree_size < threshold 时触发局部重建
    const double eps_ = 1e-9;

    // helpers
    std::unique_ptr<Node> buildFromPoints(std::vector<std::pair<Vertex, int>> &pts, int depth);
    void updateNodeStats(std::unique_ptr<Node> &node);
    void insertRecursive(std::unique_ptr<Node> &node, const Vertex &v, int id, int depth);
    void R(const std::unique_ptr<Node> &node,
                         const Vertex &center,
                         double r2,
                         std::vector<int> &out_ids) const;
    void NN(const std::unique_ptr<Node> &node,
                     const Vertex &center,
                     Result &best) const;
    double pointDist2(const Vertex &a, const Vertex &b) const { return (a - b).squaredNorm(); }
    double boxDist2(const Node *node, const Vertex &p) const;
    void flatten(std::unique_ptr<Node> &node, std::vector<std::pair<Vertex, int>> &out_pts);
    bool eraseRecursive(std::unique_ptr<Node> &node, int id);
    void tryRebuildIfNeeded(std::unique_ptr<Node> &node);
};
} // namespace TiGER
