#pragma once

#include "common/parameters.h"

namespace TiGER {

class QualityOptimizationParameters : public APIPara {
public:
    DECLARE_PROPERTY(int, smoothKinds, 0x8);        // 允许平滑的点类型
    DECLARE_PROPERTY(double, stepRatio, 1);         // 移动步长比例
    DECLARE_PROPERTY(double, activeSetRatio, 0.98
    ); // 侧重最差还是整体，构造 activeSet 的阈值
    DECLARE_PROPERTY(double, badSetRatio, 0.01);    // 用最差的 badSetRatio 来构造 badcSet
    DECLARE_PROPERTY(int, iterNum, 100);            // 迭代次数
    DECLARE_PROPERTY(int, maxNum, 1);               // 最多cell数量
    // 优化指标
    DECLARE_PROPERTY(bool, useEquiangleSkew, false);  // 等角度偏斜
    DECLARE_PROPERTY(bool, useEquivolumeSkew, false); // 等体积偏斜
    DECLARE_PROPERTY(bool, useOrthogonal, false);     // 正交质量
    DECLARE_PROPERTY(bool, useNonOrthogonal, false);  // 最大非正交角度
    DECLARE_PROPERTY(bool, useMinWarpage, false);     // 最小曲翘度
    // 约束条件
    DECLARE_PROPERTY(bool, checkVolume, true);      // 体积
    DECLARE_PROPERTY(bool, checkAspectRatio, true); // 纵横比
    DECLARE_PROPERTY(bool, checkWarpage, true);     // 曲翘度
};

} // namespace TiGER
