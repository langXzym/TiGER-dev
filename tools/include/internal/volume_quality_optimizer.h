#pragma once

#include "internal/volume_quality_evaluator.h"
#include "quality_optimization_parameters.h"

#include <Eigen/Core>
#include <vector>

namespace TiGER {

class VolumeQualityOptimizer : public VolumeQualityEvaluator {
public:
    using SuperClass = VolumeQualityEvaluator;

    VolumeQualityOptimizer() = default;

    void init(const MatrixX3d &V,
              const std::vector<int> &conn,
              const std::vector<int> &offset,
              const std::vector<MetricType> &types);

    bool smoothPass(const std::vector<int> &kind, const QualityOptimizationParameters &args);

    void getResult(MatrixX3d &V) const { V = V_; }

private:
    struct {
        int smoothKinds;
        double stepRatio;
        double activeSetRatio;
        double badSetRatio;
        int maxNum;
        bool useOrthogonal;
        bool useNonOrthogonal;
        bool useEquiangleSkew;
        bool useEquivolumeSkew;
        bool useMinWarpage;
        bool checkVolume;
        bool checkAspectRatio;
        bool checkWarpage;
    } args_;

    // 单元质量评分函数，越低越差
    double score(int cellID) const
    {
        return (orthogonals_[cellID] * args_.useOrthogonal) -
               (nonOrthogonals_[cellID] * args_.useNonOrthogonal) -
               (equiangleSkews_[cellID] * args_.useEquiangleSkew) -
               (equivolumeSkews_[cellID] * args_.useEquivolumeSkew) +
               (minWarpages_[cellID] * args_.useMinWarpage);
    }

    int nVerts_ = 0;                          // 顶点数
    int nCells_ = 0;                          // 单元数
    int maxColor_ = -1;                       // 最大染色数
    int cacheReady_ = 0;                      // 缓存是否准备好
    int itn_ = 0;                             // 当前迭代次数
    std::vector<int> color_;                  // 顶点颜色
    std::vector<int> kind_;                   // 顶点类型
    std::vector<std::vector<int>> vcAdj_;     // 顶点周围的单元
    std::vector<std::vector<int>> vvCellAdj_; // 顶点周围的顶点（通过单元）
    std::vector<std::vector<int>> vvEdgeAdj_; // 顶点周围的顶点（通过边）
private:
    void parseParameters(const QualityOptimizationParameters &args);

    bool nonSmooth(int vertexID);

    bool lineSearch(int vertexID,
                    const Eigen::RowVector3d &d,
                    Eigen::RowVector3d &bestPos,
                    double &bestQuality);

    Eigen::RowVector3d computeGrad(int vertexID, const std::vector<int> &activeSet);
};

} // namespace TiGER
