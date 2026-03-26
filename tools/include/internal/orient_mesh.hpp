#pragma once

#include "dsu.hpp"
#include "logger.hpp"
#include "matrix_to_list.hpp"
#include "pair_hash.hpp"

#include <igl/winding_number.h>

namespace TiGER {

class OrientMesh {
public:
    static constexpr int NON_MANIFOLD_EDGE_TAG = -1;

    OrientMesh(const Eigen::MatrixXd &pMat, const Eigen::MatrixXi &fMat)
        : pMat_(pMat)
        , fMat_(fMat)
        , nBlock_(0)
    {
        isOutward_ = Eigen::VectorXi::Constant(fMat_.rows(), 1);
        blockMark_.resize(fMat_.rows());
    }

    void resetOrient()
    {
        Eigen::MatrixX4i ngh = Eigen::MatrixX4i::Constant(fMat_.rows(), 4, NON_MANIFOLD_EDGE_TAG);
        if (buildBlock(ngh)) {
            TiGER_WARNING() << "Non-manifold edge found! ignore corresponding edges." << "\n";
        }

        std::vector<bool> isReset(nBlock_);
        for (int i = 0; i < fMat_.rows(); ++i) {
            if (!isReset[blockMark_(i)]) {
                isReset[blockMark_(i)] = true;
                bfsOrient(ngh, i);
            }
        }
    }

    void inOutFiltering()
    {
        // Eigen::VectorXd W;
        // igl::winding_number(pMat_, fMat_, pMat_, W);

        // Eigen::VectorXd blockWindingNumberAvg = Eigen::VectorXd::Zero(nBlock_);
        // Eigen::VectorXi blockPointCount = Eigen::VectorXi::Zero(nBlock_);
        // std::vector<bool> visited(pMat_.rows());
        // for (int i = 0; i < fMat_.rows(); ++i) {
        //     int col = getFCols(i);
        //     int bId = blockMark_(i);
        //     for (int j = 0; j < col; ++j) {
        //         int pId = fMat_(i, j);
        //         if (!visited[pId]) {
        //             visited[pId] = true;
        //             blockWindingNumberAvg[bId] += W(pId);
        //             blockPointCount[bId] += 1;
        //         }
        //     }
        // }

        // std::vector<bool> isOrient(nBlock_);
        // for (int i = 0; i < nBlock_; ++i) {
        //     if (blockPointCount(i) > 0) {
        //         blockWindingNumberAvg(i) /= blockPointCount(i);
        //     }
        //     if (blockWindingNumberAvg(i) > 0) {
        //         isOrient[i] = true;
        //     }
        // }
        for (int i = 0; i < fMat_.rows(); ++i) {
            // if (isOrient[blockMark_(i)]) {
            int col = getFCols(i);
            if (col == 3) {
                std::swap(fMat_(i, 0), fMat_(i, 1));
            } else if (col == 4) {
                std::swap(fMat_(i, 1), fMat_(i, 3));
            }
            // }
        }
    }

    void getOutwardFace(std::vector<int> &face)
    {
        face.clear();
        for (int i = 0; i < isOutward_.rows(); ++i) {
            if (isOutward_(i)) {
                face.push_back(i);
            }
        }
    }
    void getInwardFace(std::vector<int> &face)
    {
        face.clear();
        for (int i = 0; i < isOutward_.rows(); ++i) {
            if (!isOutward_(i)) {
                face.push_back(i);
            }
        }
    }

    void getFacets(Eigen::MatrixXi &fMat) { fMat = fMat_; }
    void getFacets(std::vector<std::vector<int>> &fList) { TiGER::matrixToList(fMat_, fList); }

    void getMarks(Eigen::VectorXi &mark) { mark = blockMark_; }
    void getMarks(std::vector<int> &mark)
    {
        mark.resize(fMat_.rows());
        std::copy(blockMark_.data(), blockMark_.data() + blockMark_.size(), mark.begin());
    }

private:
    int getFCols(int row) { return (fMat_.cols() == 4 && fMat_(row, 3) != -1) ? 4 : 3; }

    bool buildBlock(Eigen::MatrixX4i &ngh)
    {
        bool isManifold = false;
        std::unordered_map<std::pair<int, int>, std::vector<int>, pair_hash> edgeToFace;
        for (int i = 0; i < fMat_.rows(); ++i) {
            int col = getFCols(i);
            for (int j = 0; j < col; ++j) {
                int u = fMat_(i, (j + 1) % col);
                int v = fMat_(i, (j + 2) % col);
                edgeToFace[makePairInOrder(u, v)].push_back(i);
            }
        }

        DSU dsu(fMat_.rows());
        for (int i = 0; i < fMat_.rows(); ++i) {
            int col = getFCols(i);
            for (int j = 0; j < col; ++j) {
                int u = fMat_(i, (j + 1) % col);
                int v = fMat_(i, (j + 2) % col);
                bool isCurEdgeManifold = true;
                if (edgeToFace[makePairInOrder(u, v)].size() != 2) {
                    isManifold = true;
                    isCurEdgeManifold = false;
                }

                if (isCurEdgeManifold) {
                    int nbFacet;
                    if (edgeToFace[makePairInOrder(u, v)][0] == i) {
                        nbFacet = edgeToFace[makePairInOrder(u, v)][1];
                    } else {
                        nbFacet = edgeToFace[makePairInOrder(u, v)][0];
                    }

                    ngh(i, j) = nbFacet;
                    dsu.merge(i, nbFacet);
                }
            }
        }

        std::unordered_map<int, int> tmpblocks;
        for (int i = 0; i < fMat_.rows(); ++i) {
            int parent = dsu.leader(i);
            if (!tmpblocks.count(parent)) {
                tmpblocks[parent] = nBlock_++;
            }
            blockMark_(i) = tmpblocks[parent];
        }

        return isManifold;
    }

    void bfsOrient(const Eigen::MatrixX4i &ngh, int startIdx)
    {
        std::unordered_set<int> elemVisited;
        std::vector<int> blockFacets;
        elemVisited.insert(startIdx);
        blockFacets.push_back(startIdx);
        // 广度优先搜索所有面，并根据流形准则重新定向这些面
        for (size_t i = 0; i < blockFacets.size(); ++i) {
            int curIdx = blockFacets[i];
            int curCol = getFCols(curIdx);
            auto curFacet = fMat_.row(curIdx);

            // curVerts : V global Id - V local Id
            std::unordered_map<int, int> curVerts;
            for (int j = 0; j < curCol; ++j) {
                curVerts[curFacet(j)] = j;
            }
            for (int j = 0; j < curCol; ++j) {
                // 当前邻居元素
                if (ngh(curIdx, j) == NON_MANIFOLD_EDGE_TAG || elemVisited.count(ngh(curIdx, j))) {
                    continue;
                }

                int nghIdx = ngh(curIdx, j);
                int nghCol = getFCols(nghIdx);
                auto nghFacet = fMat_.row(nghIdx);
                elemVisited.insert(nghIdx);

                int tmpV = 0;
                while (tmpV < nghCol && curVerts.count(nghFacet(tmpV))) {
                    tmpV++;
                }

                int u = nghFacet((tmpV + 1) % nghCol);
                int v = nghFacet((tmpV + 2) % nghCol);
                int curu = curVerts[u];
                int curv = curVerts[v];
                if ((curCol == 3 && (curu + 1) % 3 == curv) ||
                    (curCol == 4 && ((curu + 1) % 4 == curv || (curu - 1 + 4) % 4 == curv))) {
                    if (curCol != nghCol) {
                        std::swap(nghFacet((tmpV + 1) % nghCol),
                                  nghFacet((tmpV + (curCol == 3 ? 3 : 2)) % nghCol));
                        isOutward_(nghIdx) ^= 1;
                    } else {
                        std::swap(nghFacet((tmpV + 1) % curCol),
                                  nghFacet((tmpV + (curCol == 3 ? 2 : 3)) % curCol));
                        isOutward_(nghIdx) ^= 1;
                    }
                }
                blockFacets.push_back(nghIdx);
            }
        }

        if (pMat_.cols() == 3) {
            // 计算体积
            double volume = 0;
            for (auto facet : blockFacets) {
                int col = getFCols(facet);
                if (col == 3) {
                    auto v0 = pMat_.row(fMat_(facet, 0));
                    auto v1 = pMat_.row(fMat_(facet, 1));
                    auto v2 = pMat_.row(fMat_(facet, 2));
                    Eigen::Vector3d e10 = v1 - v0;
                    Eigen::Vector3d e20 = v2 - v0;
                    double tVol = e10.cross(e20).dot(v0);
                    volume += tVol / 6.0;
                } else if (col == 4) {
                    auto v0 = pMat_.row(fMat_(facet, 0));
                    auto v1 = pMat_.row(fMat_(facet, 1));
                    auto v2 = pMat_.row(fMat_(facet, 2));
                    auto v3 = pMat_.row(fMat_(facet, 3));

                    Eigen::Vector3d e10 = v1 - v0;
                    Eigen::Vector3d e20 = v2 - v0;
                    double tVol1 = e10.cross(e20).dot(v0);

                    Eigen::Vector3d e30 = v3 - v0;
                    double tVol2 = e20.cross(e30).dot(v0);

                    volume += (tVol1 + tVol2) / 6.0;
                }
            }

            if (volume < 0) {
                for (auto facet : blockFacets) {
                    int col = getFCols(facet);
                    if (col == 3) {
                        std::swap(fMat_(facet, 0), fMat_(facet, 1));
                    } else if (col == 4) {
                        std::swap(fMat_(facet, 1), fMat_(facet, 3));
                    }
                    isOutward_(facet) ^= 1;
                }
            }
        }
    }

private:
    Eigen::MatrixXd pMat_;
    Eigen::MatrixXi fMat_;
    Eigen::VectorXi blockMark_;
    Eigen::VectorXi isOutward_;

    int nBlock_;
};
} // namespace TiGER
