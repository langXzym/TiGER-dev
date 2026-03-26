#pragma once

#include "../parallel_for.hpp"
#include "common/definitions.h"

#include <Eigen/Dense>

#include <algorithm>
#include <numeric>
#include <queue>

namespace TiGER {

/**
 * @brief 基于Eigen简单实现的KD-Tree
 */
template <typename DerivedV, typename DerivedC = Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>>
class Tiger_INTERNAL KDTree {
public:
    const double pi = std::acos(-1);
    using Vertices = Eigen::Matrix<double, Eigen::Dynamic, DerivedV::ColsAtCompileTime>;
    using Topos = Eigen::Matrix<int, Eigen::Dynamic, DerivedC::RowsAtCompileTime>;
    using BBox = std::array<double, 2 * DerivedV::ColsAtCompileTime>;
    using Normals = Eigen::MatrixX3d;

    explicit KDTree() {}
    explicit KDTree(const Eigen::MatrixBase<DerivedV> &vertices) { init(vertices); }
    explicit KDTree(const Eigen::MatrixBase<DerivedV> &vertices,
                    const Eigen::MatrixBase<DerivedC> &topos)
        : V_(vertices)
        , F_(topos)
    {
        if (V_.rows() == 0 || V_.cols() == 0 || F_.rows() == 0 || F_.cols() == 0) {
            return;
        }

        const size_t n = F_.rows();
        const size_t m = F_.cols();

        bboxes_.resize(n);
        FN_.resize(n, 3);
        TiGER::parallelFor(size_t(0), n, [&](int i) {
            if (m == 2) {
                Eigen::VectorXd v0 = V_.row(F_(i, 0));
                Eigen::VectorXd v1 = V_.row(F_(i, 1));

                for (int j = 0; j < V_.cols(); ++j) {
                    bboxes_[i][j] = std::min(v0[j], v1[j]);
                    bboxes_[i][j + V_.cols()] = std::max(v0[j], v1[j]);
                }
            } else if (m == 3) {
                Eigen::Vector3d v0 = V_.row(F_(i, 0));
                Eigen::Vector3d v1 = V_.row(F_(i, 1));
                Eigen::Vector3d v2 = V_.row(F_(i, 2));

                Eigen::Vector3d edge1 = v1 - v0;
                Eigen::Vector3d edge2 = v2 - v0;
                FN_.row(i) = edge1.cross(edge2).normalized();

                for (int j = 0; j < V_.cols(); ++j) {
                    bboxes_[i][j] = std::min({v0[j], v1[j], v2[j]});
                    bboxes_[i][j + V_.cols()] = std::max({v0[j], v1[j], v2[j]});
                }
            }
        });

        std::vector<int> indices(F_.rows());
        std::iota(indices.begin(), indices.end(), 0);
        if (m == 2) {
            root_ = buildEdges(indices, 0);
        } else if (m == 3) {
            root_ = buildTopos(indices, 0);
        }
    }

    void init(const Eigen::MatrixBase<DerivedV> &vertices)
    {
        V_ = vertices;
        if (V_.rows() == 0 || V_.cols() == 0) {
            return;
        }

        std::vector<int> indices(V_.rows());
        std::iota(indices.begin(), indices.end(), 0);

        root_ = buildVextex(indices, 0);
    }

    /**
     * @brief 查询最近点
     */
    int query(const Eigen::Vector3d &q) const
    {
        if (!root_) {
            return -1;
        }

        return NN(q);
    }
    int query(int index) const
    {
        if (!root_ || index < 0 || index >= V_.rows()) {
            return -1;
        }
        return NN(V_.col(index));
    }

    /**
     * @brief 查询最近的k个点
     */
    void query(const Eigen::Vector3d &q,
               int k,
               std::vector<int> &result,
               std::vector<double> &dists) const
    {
        if (!root_) {
            return;
        }
        KNN(q, k, result, dists);
    }
    void query(int index, int k, std::vector<int> &result, std::vector<double> &dists) const
    {
        if (!root_ || index < 0 || index >= V_.rows()) {
            return;
        }
        KNN(V_.col(index), k, result, dists);
    }
    void query(const Eigen::Vector3d &q, int k, std::vector<int> &result) const
    {
        if (!root_) {
            return;
        }
        std::vector<double> dists;
        KNN(q, k, result, dists);
    }
    void query(int index, int k, std::vector<int> &result) const
    {
        if (!root_ || index < 0 || index >= V_.rows()) {
            return;
        }
        std::vector<double> dists;
        KNN(V_.col(index), k, result, dists);
    }

    /**
     * @brief 查询半径为radius内的点
     */
    void query(const Eigen::Vector3d &q, double radius, std::vector<int> &result) const
    {
        if (!root_) {
            return;
        }

        R(q, radius, result);
    }
    void query(int index, double radius, std::vector<int> &result) const
    {
        if (!root_ || index < 0 || index >= V_.rows()) {
            return;
        }
        R(V_.row(index), radius, result);
    }

    /**
     * @brief 射线第一个穿过的三角形（不带角度过滤）
     */
    int query(const Eigen::Vector3d &origin, const Eigen::Vector3d &direction, double &dist) const
    {
        return query(origin, direction, dist, 0.0);
    }

    /**
     * @brief 射线第一个穿过的三角形（带角度过滤）
     */
    int query(const Eigen::Vector3d &origin,
              const Eigen::Vector3d &direction,
              double &dist,
              double angle) const
    {
        if (!root_ || F_.rows() == 0) {
            dist = std::numeric_limits<double>::max();
            return -1;
        }

        // 计算角度阈值对应的余弦值
        double cosineThreshold = 1.0;
        if (angle > 0.0) {
            double radianThreshold = angle * pi / 180.0;
            cosineThreshold = std::cos(radianThreshold);
        }

        int result = -1;
        dist = std::numeric_limits<double>::max();
        rayIntersect(root_.get(), origin, direction.normalized(), dist, result, cosineThreshold);
        return result;
    }

protected:
    struct Node {
        int index;
        int splitDim;
        BBox bbox;
        std::unique_ptr<Node> l;
        std::unique_ptr<Node> r;

        Node(int idx, int dim)
            : index(idx)
            , splitDim(dim)
            , l(nullptr)
            , r(nullptr)
        {}

        Node(int idx, int dim, const BBox &box)
            : index(idx)
            , splitDim(dim)
            , bbox(box)
            , l(nullptr)
            , r(nullptr)
        {}
    };

    std::unique_ptr<Node> root_;
    Vertices V_;
    Topos F_;
    std::vector<BBox> bboxes_;
    Normals FN_;

protected:
    std::unique_ptr<Node> buildVextex(std::vector<int> &indices, int dep)
    {
        if (indices.empty()) {
            return nullptr;
        }

        const int k = V_.cols();
        // const int axis = dep % k;
        int axis = splitAxis(indices);
        auto mid = indices.begin() + indices.size() / 2;
        std::nth_element(indices.begin(), mid, indices.end(), [&](int a, int b) {
            return V_(a, axis) < V_(b, axis);
        });

        auto node = std::make_unique<Node>(*mid, axis);
        std::vector<int> l(indices.begin(), mid);
        std::vector<int> r(mid + 1, indices.end());
        node->l = buildVextex(l, dep + 1);
        node->r = buildVextex(r, dep + 1);

        return node;
    }

    std::unique_ptr<Node> buildEdges(std::vector<int> &indices, int dep)
    {
        if (indices.empty()) {
            return nullptr;
        }

        const int axis = dep % V_.cols();
        auto mid = indices.begin() + indices.size() / 2;
        std::nth_element(indices.begin(), mid, indices.end(), [&](int a, int b) {
            Eigen::VectorXd ca = (V_.row(F_(a, 0)) + V_.row(F_(a, 1))) / 2.0;
            Eigen::VectorXd cb = (V_.row(F_(b, 0)) + V_.row(F_(b, 1))) / 2.0;
            return ca[axis] < cb[axis];
        });

        auto node = std::make_unique<Node>(*mid, axis, bboxes_[*mid]);
        std::vector<int> l(indices.begin(), mid);
        std::vector<int> r(mid + 1, indices.end());

        node->l = buildEdges(l, dep + 1);
        node->r = buildEdges(r, dep + 1);
        if (node->l) {
            for (int i = 0; i < V_.cols(); ++i) {
                node->bbox[i] = std::min(node->bbox[i], node->l->bbox[i]);
                node->bbox[i + V_.cols()] =
                    std::max(node->bbox[i + V_.cols()], node->l->bbox[i + V_.cols()]);
            }
        }
        if (node->r) {
            for (int i = 0; i < V_.cols(); ++i) {
                node->bbox[i] = std::min(node->bbox[i], node->r->bbox[i]);
                node->bbox[i + V_.cols()] =
                    std::max(node->bbox[i + V_.cols()], node->r->bbox[i + V_.cols()]);
            }
        }
        return node;
    }

    std::unique_ptr<Node> buildTopos(std::vector<int> &indices, int dep)
    {
        if (indices.empty()) {
            return nullptr;
        }

        const int axis = dep % V_.cols();
        auto mid = indices.begin() + indices.size() / 2;
        std::nth_element(indices.begin(), mid, indices.end(), [&](int a, int b) {
            Eigen::Vector3d ca = (V_.row(F_(a, 0)) + V_.row(F_(a, 1)) + V_.row(F_(a, 2))) / 3.0;
            Eigen::Vector3d cb = (V_.row(F_(b, 0)) + V_.row(F_(b, 1)) + V_.row(F_(b, 2))) / 3.0;
            return ca[axis] < cb[axis];
        });

        auto node = std::make_unique<Node>(*mid, axis, bboxes_[*mid]);
        std::vector<int> l(indices.begin(), mid);
        std::vector<int> r(mid + 1, indices.end());
        node->l = buildTopos(l, dep + 1);
        node->r = buildTopos(r, dep + 1);
        if (node->l) {
            for (int i = 0; i < V_.cols(); ++i) {
                node->bbox[i] = std::min(node->bbox[i], node->l->bbox[i]);
                node->bbox[i + V_.cols()] =
                    std::max(node->bbox[i + V_.cols()], node->l->bbox[i + V_.cols()]);
            }
        }
        if (node->r) {
            for (int i = 0; i < V_.cols(); ++i) {
                node->bbox[i] = std::min(node->bbox[i], node->r->bbox[i]);
                node->bbox[i + V_.cols()] =
                    std::max(node->bbox[i + V_.cols()], node->r->bbox[i + V_.cols()]);
            }
        }

        return node;
    }

private:
    int splitAxis(const std::vector<int> &indices) const
    {
        const int k = V_.cols();
        if (indices.size() <= 1) {
            return 0;
        }

        std::vector<double> variances(k, 0.0);

        // 计算每个维度的方差
        TiGER::parallelFor(0, k, [&](int dim) {
            // 计算均值
            double mean = 0.0;
            for (int idx : indices) {
                mean += V_(idx, dim);
            }
            mean /= indices.size();

            // 计算方差
            double variance = 0.0;
            for (int idx : indices) {
                double diff = V_(idx, dim) - mean;
                variance += diff * diff;
            }
            variance /= indices.size();

            variances[dim] = variance;
        });

        // 返回方差最大的维度
        return std::distance(variances.begin(),
                             std::max_element(variances.begin(), variances.end()));
    }

    double distance(const Eigen::Vector3d &a, const Eigen::Vector3d &b) const
    {
        return (a - b).squaredNorm();
    }

    double distance(const Eigen::VectorXd &q, int edgeIdx) const
    {
        const Eigen::VectorXd &a = V_.row(this->E_(edgeIdx, 0));
        const Eigen::VectorXd &b = V_.row(this->E_(edgeIdx, 1));

        const Eigen::VectorXd ab = b - a;
        const Eigen::VectorXd aq = q - a;

        const double t = aq.dot(ab) / ab.squaredNorm();

        if (t <= 0.0) {
            return aq.squaredNorm();                 // 最近点为A
        } else if (t >= 1.0) {
            return (q - b).squaredNorm();            // 最近点为B
        } else {
            const Eigen::VectorXd proj = a + t * ab; // 投影点
            return (q - proj).squaredNorm();
        }
    }

    bool intersectBBox(const BBox &bbox,
                       const Eigen::Vector3d &origin,
                       const Eigen::Vector3d &invDir,
                       double &tMin,
                       double &tMax) const
    {
        const int dim = V_.cols();
        tMin = -std::numeric_limits<double>::max();
        tMax = std::numeric_limits<double>::max();

        for (int i = 0; i < dim; ++i) {
            double t1 = (bbox[i] - origin[i]) * invDir[i];
            double t2 = (bbox[i + dim] - origin[i]) * invDir[i];

            double tNear = std::min(t1, t2);
            double tFar = std::max(t1, t2);

            tMin = std::max(tMin, tNear);
            tMax = std::min(tMax, tFar);

            if (tMin > tMax) {
                return false;
            }
        }

        return tMax >= 0;
    }

    bool intersectTriangle(const Eigen::Vector3d &origin,
                           const Eigen::Vector3d &direction,
                           int idx,
                           double &t) const
    {
        const Eigen::Vector3d v0 = V_.row(F_(idx, 0));
        const Eigen::Vector3d v1 = V_.row(F_(idx, 1));
        const Eigen::Vector3d v2 = V_.row(F_(idx, 2));

        Eigen::Vector3d edge1 = v1 - v0;
        Eigen::Vector3d edge2 = v2 - v0;
        Eigen::Vector3d h = direction.cross(edge2);
        double a = edge1.dot(h);

        if (a > -1e-6 && a < 1e-6) {
            return false; // 光线与三角形平行
        }

        double f = 1.0 / a;
        Eigen::Vector3d s = origin - v0;
        double u = f * s.dot(h);

        if (u < 0.0 || u > 1.0) {
            return false;
        }

        Eigen::Vector3d q = s.cross(edge1);
        double v = f * direction.dot(q);

        if (v < 0.0 || u + v > 1.0) {
            return false;
        }

        t = f * edge2.dot(q);
        return t > 1e-6;
    }

    void rayIntersect(Node *node,
                      const Eigen::Vector3d &origin,
                      const Eigen::Vector3d &direction,
                      double &tMin,
                      int &hit,
                      double angle) const
    {
        if (!node) {
            return;
        }

        double boxMin, boxMax;
        Eigen::Vector3d invDir = direction.array().inverse();
        if (!intersectBBox(node->bbox, origin, invDir, boxMin, boxMax)) {
            return;
        }

        double t;
        if (intersectTriangle(origin, direction, node->index, t)) {
            const Eigen::Vector3d &normal = FN_.row(node->index);
            double cosine = std::abs(normal.dot(direction));

            if ((cosine - angle) <= 1E-14) {
                if (t < tMin) {
                    tMin = t;
                    hit = node->index;
                }
            }
        }

        double splitVal =
            (node->bbox[node->splitDim] + node->bbox[node->splitDim + V_.cols()]) * 0.5;
        if (origin[node->splitDim] < splitVal) {
            rayIntersect(node->l.get(), origin, direction, tMin, hit, angle);
            if (tMin > boxMin) {
                rayIntersect(node->r.get(), origin, direction, tMin, hit, angle);
            }
        } else {
            rayIntersect(node->r.get(), origin, direction, tMin, hit, angle);
            if (tMin > boxMin) {
                rayIntersect(node->l.get(), origin, direction, tMin, hit, angle);
            }
        }
    }

    int NN(const Eigen::Vector3d &q) const
    {
        if (!root_) {
            return -1;
        }

        int idx = -1;
        double dist = std::numeric_limits<double>::max();

        std::vector<Node *> stack;
        stack.reserve(64);

        Node *current = root_.get();
        const double *qPtr = q.data();

        while (current != nullptr || !stack.empty()) {
            while (current != nullptr) {
                stack.push_back(current);

                // 内联距离计算和比较
                const Eigen::Vector3d &candidate = V_.row(current->index);
                double distSq = 0.0;
                for (int i = 0; i < 3; ++i) {
                    double diff = qPtr[i] - candidate[i];
                    distSq += diff * diff;
                    if (distSq > dist) {
                        break; // 提前终止距离计算
                    }
                }

                if (distSq < dist) {
                    dist = distSq;
                    idx = current->index;
                }

                const int axis = current->splitDim;
                current = (qPtr[axis] < candidate[axis]) ? current->l.get() : current->r.get();
            }

            if (stack.empty()) {
                break;
            }

            current = stack.back();
            stack.pop_back();

            // 检查是否需要搜索另一侧
            const int axis = current->splitDim;
            const double diff = qPtr[axis] - V_(current->index, axis);

            if (diff * diff < dist) {
                Node *other = (diff < 0) ? current->r.get() : current->l.get();
                if (other) {
                    current = other;
                    continue;
                }
            }

            current = nullptr;
        }

        return idx;
    }

    void KNN(const Eigen::Vector3d &q,
             int k,
             std::vector<int> &result,
             std::vector<double> &dists) const
    {
        if (!root_) {
            return;
        }

        std::priority_queue<std::pair<double, int>> pq;

        // 使用栈模拟递归
        std::vector<Node *> stack;
        stack.reserve(64);
        Node *current = root_.get();

        // 第一阶段：沿着查询点的路径向下遍历
        while (current != nullptr) {
            stack.push_back(current);
            const int axis = current->splitDim;
            if (q[axis] < V_(current->index, axis)) {
                current = current->l.get();
            } else {
                current = current->r.get();
            }
        }

        // 第二阶段：回溯处理节点
        while (!stack.empty()) {
            current = stack.back();
            stack.pop_back();

            // 计算当前节点的距离
            double curDist = distance(q, V_.row(current->index));
            if (pq.size() < k) {
                pq.emplace(curDist, current->index);
            } else if (curDist < pq.top().first) {
                pq.pop();
                pq.emplace(curDist, current->index);
            }

            // 检查另一侧子树是否需要搜索
            const int axis = current->splitDim;
            const double diff = q[axis] - V_(current->index, axis);

            if (pq.size() < k || diff * diff < pq.top().first) {
                // 选择另一侧子树
                Node *other = (diff < 0) ? current->r.get() : current->l.get();
                if (other) {
                    // 将另一侧子树的所有左/右节点加入栈中
                    Node *temp = other;
                    while (temp != nullptr) {
                        stack.push_back(temp);
                        const int tempAxis = temp->splitDim;
                        if (q[tempAxis] < V_(temp->index, tempAxis)) {
                            temp = temp->l.get();
                        } else {
                            temp = temp->r.get();
                        }
                    }
                }
            }
        }

        // 将结果转换到输出向量
        result.reserve(k);
        dists.reserve(k);
        while (!pq.empty()) {
            result.emplace_back(pq.top().second);
            dists.emplace_back(pq.top().first);
            pq.pop();
        }
    }

    void R(const Eigen::Vector3d &q, double radius, std::vector<int> &result) const
    {
        if (!root_) {
            return;
        }

        const double radiusSq = radius * radius;

        // 使用栈模拟递归
        std::vector<Node *> stack;
        stack.reserve(64);
        Node *current = root_.get();
        while (current != nullptr) {
            stack.push_back(current);
            const int axis = current->splitDim;
            if (q[axis] < V_(current->index, axis)) {
                current = current->l.get();
            } else {
                current = current->r.get();
            }
        }
        while (!stack.empty()) {
            current = stack.back();
            stack.pop_back();

            // 检查当前节点是否在半径内
            double current_dist = distance(q, V_.row(current->index));
            if (current_dist <= radiusSq) {
                result.emplace_back(current->index);
            }

            // 检查另一侧子树是否需要搜索
            const int axis = current->splitDim;
            const double diff = q[axis] - V_(current->index, axis);

            if (diff * diff <= radiusSq) {
                // 选择另一侧子树
                Node *other = (diff < 0) ? current->r.get() : current->l.get();
                if (other) {
                    // 将另一侧子树的所有左/右节点加入栈中
                    Node *temp = other;
                    while (temp != nullptr) {
                        stack.push_back(temp);
                        const int tempAxis = temp->splitDim;
                        if (q[tempAxis] < V_(temp->index, tempAxis)) {
                            temp = temp->l.get();
                        } else {
                            temp = temp->r.get();
                        }
                    }
                }
            }
        }
    }
};

} // namespace TiGER
