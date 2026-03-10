#include <Eigen/Core>
#include "geom_func.h"

#include <algorithm>
#include <map>
#include <set>
#include <stack>
#include <unordered_map>
#include <vector>


// Add the header file that contains the Args definition
// #include "your_args_header.h"

using vec2d = Eigen::Vector2d;
using vec2i = Eigen::Vector2i;

struct Args {
    double JudgeIntersection_eps = 1e-6; // TODO: 需要调整
};

bool JudgeFrontIntersection(const Args& configure, const int& a_id,
                            const int& b_id, const int& c_id, const int& d_id,
                            const vec2d& a, const vec2d& b, const vec2d& c,
                            const vec2d& d) {
  double eps = configure.JudgeIntersection_eps;

  /* 这种情况不能算前沿边相交
                    /
                   /
                  /
             *-------
  */
  if (a_id == c_id || a_id == d_id || b_id == c_id || b_id == d_id) {
    return false;
  }

  double d1 = ToLeftTest(c, d, a);
  double d2 = ToLeftTest(c, d, b);
  double d3 = ToLeftTest(a, b, c);
  double d4 = ToLeftTest(a, b, d);

  // 异号，一定相交
  if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
      ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) {
    return true;
  }

  /* 以下四条是为了找到这种情况
                    /
                   /
                  /
          ---*----
  */
  if (fabs(d1) < eps && OnSegment(c, d, a)) {  // TODO: eps 需要修改
    return true;
  }

  if (fabs(d2) < eps && OnSegment(c, d, b)) {
    return true;
  }

  if (fabs(d3) < eps && OnSegment(a, b, c)) {
    return true;
  }

  if (fabs(d4) < eps && OnSegment(a, b, d)) {
    return true;
  }
  return false;
}

double ToLeftTest(const vec2d& pi, const vec2d& pj, const vec2d& pk)  // 叉乘
{
  double pa[2] = {pi.x(), pi.y()};
  double pb[2] = {pj.x(), pj.y()};
  double pc[2] = {pk.x(), pk.y()};

  return TiGER_GEOM_FUNC::orient2d(pa, pb, pc);
};

bool OnSegment(const vec2d& pi, const vec2d& pj, const vec2d& pk) {
  // 判断点pk是否在线段 pi,pj 上

  /* 这种情况不能算在线段上
                    /
                   /
                  /
*-------
  */
  if ((pk - pi).norm() < 1e-8 || (pk - pj).norm() < 1e-8) return false;

  /* 这种情况算在线段上
                    /
                   /
                  /
          ---*----
  */
  return (std::min(pi.x(), pj.x())  <= pk.x() && pk.x() <= std::max(pi.x(), pj.x())  &&
          std::min(pi.y(), pj.y())  <= pk.y() && pk.y() <= std::max(pi.y(), pj.y()) );
  return true;
}