#pragma once

#include "mesh_quality_evaluator.hpp"

namespace TiGER {

class VolumeQualityEvaluator : public MeshQualityEvaluator {
public:
    VolumeQualityEvaluator() = default;
    VolumeQualityEvaluator(const MatrixX3d &V,
                           const std::vector<int> &conn,
                           const std::vector<int> &offset,
                           const std::vector<MetricType> &types);

    void init(const MatrixX3d &V, const MatrixXi &F) override;
    void init(const MatrixX3d &V,
              const std::vector<int> &conn,
              const std::vector<int> &offset,
              const std::vector<MetricType> &types) override;
    // void init(const MatrixX3d &V, const std::vector<Cell> &cells) override;

    void evaluate() override;

    std::unique_ptr<Metric> getMetric() const override
    {
        return std::make_unique<VolumeMetric>(metric_);
    }

    // 体积
    std::tuple<double, Vector3d, double> volume(int cellID) const;
    void computeVolume();

    // 等角度偏斜
    double equiangleSkew(int cellID) const;
    void computeEquiangleSkew();

    // 等体积偏斜

    double equivolumeSkew(int cellID) const;
    void computeEquivolumeSkew();

    // 偏斜度
    double skewness(int cellID) const;
    void computeSkewness();

    // 正交质量
    double orthogonal(int cellID) const;
    void computeOrthogonal();

    // 最大非正交角度
    double nonOrthogonal(int cellID) const;
    void computeNonOrthogonal();

    // 纵横比
    double aspectRatio(int cellID) const;
    void computeAspectRatio();

    // 最小曲翘度
    double minWarpage(int cellID) const;
    void computeMinWarpage();

    // 最大曲翘度
    double maxWarpage(int cellID) const;
    void computeMaxWarpage();

    // 更新单元质量
    void update(int cellID);

protected:
    void buildCellAdjacency();

    std::vector<double> volumes_;
    std::vector<double> componentVolumes_;
    std::vector<double> orthogonals_;
    std::vector<double> equiangleSkews_;
    std::vector<double> equivolumeSkews_;
    std::vector<double> skewnesses_;
    std::vector<Eigen::Vector3d> cellCenters_;
    std::vector<double> maxAngles_;
    std::vector<double> minAngles_;
    std::vector<double> nonOrthogonals_;
    std::vector<double> aspectRatios_;
    std::vector<double> minWarpages_;
    std::vector<double> maxWarpages_;

private:
    void getCellCoords(int cellID, Eigen::Vector3d vertex[8]) const;

    VolumeMetric metric_;
    std::vector<std::vector<int>> ffAdj_; // 共面邻接单元
    // std::vector<std::vector<int>> vcAdj_; // 共点邻接单元
};

} // namespace TiGER
