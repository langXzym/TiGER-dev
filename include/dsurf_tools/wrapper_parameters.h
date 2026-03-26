#pragma once
#include "../common/parameters.h"
#include <array>
#include <sstream>
#include <vector>

namespace TiGER {

class WrapperParameters : public APIPara {
public:
    typedef std::vector<int> FaceIdList;
    typedef std::array<double, 3> Point;
    typedef std::vector<Point> PointsList;
    typedef std::vector<std::pair<int, int>> EdgeList;
    enum class ExtractSurfaceType {
        OUTER,
        MAX_INNER,
        KTH_LARGEST,
        SEEDPOINT,
    };

    DEFINE_SETTER(bool,
                  deleteShortFeature,
                  WrapperParameters,
                  false);                                      // 精度参数, 差小于doubleEps视为相等
    DEFINE_SETTER(double, doubleEPS, WrapperParameters, 1e-6); // 精度参数, 差小于doubleEps视为相等
    DEFINE_SETTER(double, cartMinnLen, WrapperParameters, -1); // 笛卡尔网格的最小尺寸，0 为自适应
    DEFINE_SETTER(double, cartMaxnLen, WrapperParameters, -1); // 笛卡尔网格的最大尺寸，0 为自适应

    DEFINE_SETTER(int, curvaturePointCntbool, WrapperParameters, 1); // 是否曲率细化    0否 1是
    DEFINE_SETTER(int, curvaturePointCnt, WrapperParameters, 40);    // 曲率细化,控制细化程度

    DEFINE_SETTER(int, closePointCntbool, WrapperParameters, 1);     // 是否接近值细化  0否 1是
    DEFINE_SETTER(double,
                  closeMinnLen,
                  WrapperParameters,
                  0); // 接近值细化,控制搜索距离上下限和细化程度
    DEFINE_SETTER(double,
                  closeMaxnLen,
                  WrapperParameters,
                  0); // 接近值细化,控制搜索距离上下限和细化程度
    DEFINE_SETTER(int,
                  closePointCnt,
                  WrapperParameters,
                  4); // 接近值细化,控制搜索距离上下限和细化程度
    DEFINE_SETTER(FaceIdList,
                  closeSplitFaceId,
                  WrapperParameters,
                  FaceIdList());                                  // 需要进行接近值细化的三角id

    DEFINE_SETTER(int, fillHoleRadiusbool, WrapperParameters, 0); // 是否补洞        0否 1是
    DEFINE_SETTER(double, fillHoleRadius, WrapperParameters, 0);  // 补洞半径
    DEFINE_SETTER(double,
                  fillHolePointCnt,
                  WrapperParameters,
                  8); // 补洞点数（补洞格子尺寸为maxnLen/fillHolePointCnt）

    DEFINE_SETTER(int, featureDegbool, WrapperParameters, 1); // 是否特征提取    0否 1是
    DEFINE_SETTER(double,
                  featureDeg,
                  WrapperParameters,
                  95); // 特征识别角度值，二面角小于featureDeg会被识别为特征边
    DEFINE_SETTER(EdgeList, featureEdges, WrapperParameters, EdgeList()); // 用户指定的特征边

    DEFINE_SETTER(int, delIsolatedElementbool, WrapperParameters, 0);     // 是否删除孤立体  0否 1是
    DEFINE_SETTER(int,
                  delIsolatedElementCnt,
                  WrapperParameters,
                  0); // 删除孤立体，包面结果中面数小于等于参数的连通块会被删除

    DEFINE_SETTER(ExtractSurfaceType,
                  extractSurfaceType,
                  WrapperParameters,
                  ExtractSurfaceType::OUTER); // 提取表面的类型（外部/最大内部/第k大/种子点）
    DEFINE_SETTER(int, surfaceKth, WrapperParameters, 1);               // 第K大面
    DEFINE_SETTER(Point, surfaceSeedPoint, WrapperParameters, Point()); // 种子点

    DEFINE_SETTER(int, debugbool, WrapperParameters, 0);           // 是否输出调试用信息 0否 1是

    DEFINE_SETTER(int, leakDetectionbool, WrapperParameters, 0);   // 是否检测泄漏路径 0否 1是
    DEFINE_SETTER(Point, sourcePoint, WrapperParameters, Point()); // 泄漏源点
    DEFINE_SETTER(PointsList, targetPoint, WrapperParameters, PointsList()); // 泄漏目标点

    DEFINE_SETTER(bool, wrapRepair, WrapperParameters, false);               // 局部修复自交和退化
    DEFINE_SETTER(int,
                  wrapRepairRound,
                  WrapperParameters,
                  3); // 局部修复的迭代次数,wrapRepair为false时无效
};
} // namespace TiGER
