# 面网格生成 API 实现方案

> 撰写日期：2026-03-06  
> 基于 TiGER 网格库，实现从 CAD 模型到高质量面网格的鲁棒 API。

---

## 一、目标 API 签名

```cpp
#include "tiger.h"
#include "endpoint_dedup.hpp"

namespace mesh_api {

/**
 * @brief 面网格生成主 API
 *
 * 读取 CAD 模型，使用给定尺寸场，鲁棒地生成最终面网格。
 * 内部采用最多 4 种算法迭代尝试，失败则缩小尺寸场重试。
 *
 * @param model_path  CAD 文件路径（.step/.iges/.brep 等）
 * @param sizing_func 三维尺寸场函数 (x,y,z) -> size
 * @param params      生成参数（见 SurfaceMeshAPIParameters）
 * @return 生成的面网格（TiGER::SurfaceMesh），失败时抛出 std::runtime_error
 */
TiGER::SurfaceMesh generateSurfaceMesh(
    const std::string& model_path,
    const TiGER::SizingFunction& sizing_func,
    const SurfaceMeshAPIParameters& params = SurfaceMeshAPIParameters{});

} // namespace mesh_api
```

---

## 二、参数结构体设计

```cpp
namespace mesh_api {

struct SurfaceMeshAPIParameters {
    // ── 几何读取 ──────────────────────────────────────
    TiGER::readModelParameters read_params;   // 默认 heal=39

    // ── 曲线离散 ──────────────────────────────────────
    TiGER::CurveParameters curve_params;      // 默认参数即可

    // ── 算法参数（AFT / DT / STL 共用部分） ──────────
    TiGER::IsotropicSurfaceParametersTri aft_params;  // AFT 参数
    TiGER::IsotropicSurfaceParametersTri dt_params;   // DT+Remesh 参数
    TiGER::DtSingleSurfaceParameters     stl_params;  // STL+Remesh 参数

    // ── 迭代策略 ──────────────────────────────────────
    int  max_algo_attempts  = 3;      // 每个面最多尝试几种算法（1=AFT, 2=DT, 3=STL）
    int  max_size_retries   = 3;      // 全局尺寸缩小最多重试几次
    double size_shrink_factor = 0.7;  // 每次缩小尺寸场的比例

    // ── 合并与检测 ────────────────────────────────────
    double merge_tol        = 1e-6;   // mergeMesh 容差
    double intersect_eps    = 1e-9;   // 相交检测 eps（对应 JudgeFrontIntersection）

    // ── 日志 ──────────────────────────────────────────
    bool verbose = false;             // 是否打印详细日志
};

} // namespace mesh_api
```

---

## 三、整体流程

```
generateSurfaceMesh(model_path, sizing_func, params)
│
├─ Step 1: 读取模型
│    TiGER::readGeometry(model_path, Geo, params.read_params)
│
├─ Step 2: 曲线离散
│    for each curve in Geo.curves_:
│        PCurve_LGrid_Legacy(curve, sizing_func, params.curve_params, segments[i])
│
├─ Step 3: 逐曲面处理（带全局尺寸缩放重试）
│    for retry = 0..max_size_retries:
│        scaled_size = sizing_func * shrink_factor^retry
│        all_meshes = []
│        for each surface i:
│            sf_boundary = collect_boundary(i, segments)
│            result = try_generate_single_surface(surface[i], sf_boundary,
│                                                 scaled_size, params)
│            if result.ok: all_meshes.push(result.mesh)
│            else:         all_meshes.push(empty)
│        merged = mergeMesh(all_meshes, params.merge_tol)
│        if intersect_check(merged, params.intersect_eps): return merged
│
└─ throw runtime_error("all retries failed")
```

---

## 四、单曲面生成函数（try_generate_single_surface）

```
for each surface i:
    1. 端点去重 + DFS 绕环（endpoint_dedup）
       res = endpoint_dedup::detect_loops(sf_boundary)
       // 会就地修改 sf_boundary 各端点坐标
       if !res.ok → 记录日志，跳过本面

    2. 度数校验
       // 根据 res.dedup.canonical_coords 和 res.topo 计算每个规范点的度
       // 若存在度为 0 或奇数的点 → 报告异常（含点坐标），跳过本面
       degree_check(res)  // 自补充，见第六节 6.2

    3. 外/内环识别（UV 面积法，自补充）
       // 利用 surface->projectFunction 将每个环的规范点投影到 UV 平面
       // 用 Shoelace 公式计算有向面积，绝对值最大的环为外环，其余为内环
       loop_infos = classify_loops(res, surface)  // 自补充，见第六节 6.2

    4. 迭代尝试面网格算法
       for algo_idx = 0..max_algo_attempts-1:
           mesh = try_algo(algo_idx, surface, sf_boundary,
                           loop_infos, sizing_func, params)
           if mesh.tris.size() > 0: break

    5. 返回结果（空 mesh 表示本面失败）
```

---

## 五、三种算法接口调研

### 5.1 算法1 — AFT（Advancing Front Technique）

**函数**：`TiGER::discretize_surface::PSurf_TGrid_AFT`

```cpp
Tiger_API void PSurf_TGrid_AFT(
    std::shared_ptr<GeometrySurface>& surface,     // 几何曲面
    const std::vector<LineMesh>& boundary_segments,// 边界线网格
    const IsotropicSurfaceParametersTri& iso_args, // 各向同性参数
    const SizingFunction& sizefield,               // 尺寸场
    SurfaceMesh& output_mesh);                     // 输出网格
```

**IsotropicSurfaceParametersTri 参数说明**：

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `grid2d_mUserSpecifiedMaxEdgeLen` | double | 0 | 最大边长（0=由尺寸场决定） |
| `grid2d_mUserSpecifiedMinEdgeLen` | double | 0 | 最小边长 |
| `grid2d_mMaxAngle`               | double | 0 | 最大角度偏差 |
| `grid2d_mMaxDeviation`           | double | 0 | 最大偏差 |
| `grid2d_ExcessRate`              | double | 1.25 | 超出率 |
| `grid2d_iteration`               | int    | 5 | 迭代次数 |

**适用场景**：高质量参数化 CAD 曲面，CFD 首选。

---

### 5.2 算法2 — DT + Remesh（四叉树采样 + Delaunay）

**函数**：`TiGER::discretize_surface::PSurf_TGrid_Quadtree`

```cpp
Tiger_API void PSurf_TGrid_Quadtree(
    std::shared_ptr<GeometrySurface>& surface,
    const std::vector<LineMesh>& boundary_segments,
    const IsotropicSurfaceParametersTri& iso_args,
    const SizingFunction& sizefield,
    SurfaceMesh& output_mesh);
```

**说明**：利用四叉树加密得到初始采样点，再使用 DT2D，得到面网格，最后用 Remesh 精炼。  
参数结构与 AFT 相同（`IsotropicSurfaceParametersTri`）。

---

### 5.3 算法3 — STL + Remesh（STL 背景驱动）

**函数**：`TiGER::discretize_surface::PSurf_TGrid_STL`

```cpp
Tiger_API void PSurf_TGrid_STL(
    std::shared_ptr<GeometrySurface>& surface,
    const std::vector<std::vector<LineMesh>>& input_boundary_segments, // 注意：二维vector
    const DtSingleSurfaceParameters& dts_args,
    const SizingFunction& sizefield,
    SurfaceMesh& output_mesh);
```

**注意**：边界输入为 `vector<vector<LineMesh>>`（外环+内环分组），与 AFT/DT 不同。

**DtSingleSurfaceParameters 参数说明**：

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `grid2d_mMaxAngle`    | double | 0    | 最大角度偏差 |
| `grid2d_mMaxDeviation`| double | 0    | 最大偏差 |
| `grid2d_iteration`    | int    | 5    | 迭代次数 |
| `Imprint`             | bool   | true | 是否压印边界 |
| `infolevel`           | int    | 1    | 细化级别 |
| `sizealpha`           | double | 0.7  | 尺寸因子 |
| `layer`               | vector&lt;int&gt; | {} | 层信息 |

---

### 5.4 算法4 — Hole Filling + Remesh（预留）

**状态**：库中未实现，预留接口返回空网格并记录日志。

```cpp
// stub：直接跳过，不计入失败次数
TiGER::SurfaceMesh holeFilling_remesh_stub(
    std::shared_ptr<TiGER::GeometrySurface>& surface,
    const std::vector<TiGER::LineMesh>& boundary_segments,
    const TiGER::SizingFunction& sizefield);
// 当前实现：throw std::logic_error("HoleFilling not implemented");
// 或直接返回空 SurfaceMesh，由调用方跳过
```

---

## 六、端点去重与绕环检测 API 调研

> ⚠ `surface_loop_builder.hpp` 已废弃（存在已知问题），只使用 `endpoint_dedup.hpp`。  
> 度数校验和外/内环识别由我们在 `surface_mesh_api.hpp` 中自补充实现。

### 6.1 endpoint_dedup::detect_loops（一体化接口）

**文件**：`examples/utils/endpoint_dedup.hpp`

```cpp
// 关键返回类型（精简版）
struct LoopDetectionResult {
    bool                              ok = false;
    std::string                       message;
    DedupeResult                      dedup;   // 去重元信息
    std::vector<Eigen::Vector2i>      topo;    // 去重后拓扑边（每条 lm 一条边）
    std::vector<std::vector<int>>     loops;   // 找到的所有闭环（规范点 id 序列）
};

struct DedupeResult {
    std::vector<int>                   canonical_id;     // 每个端点的规范点 id
    std::vector<std::array<double,3>>  canonical_coords; // 规范点 3D 坐标
    double                             merge_tol_used;
    int                                num_merges;
    std::vector<MergeRecord>           merge_log;
};

// 调用
endpoint_dedup::LoopDetectionResult res =
    endpoint_dedup::detect_loops(sf_boundary);
// ⚠ 就地修改 sf_boundary 各 LineMesh 的 coord.front()/coord.back()
```

**核心策略**：自适应阈值 `eps = min_segment_length × 1e-2`，Union-Find 聚类后 DFS 寻环。

---

### 6.2 补充：度数校验（degree_check）

`endpoint_dedup` 的 DFS 不校验节点度数，需在调用后手动检查：

```cpp
// 根据 topo 边统计每个规范点度数
std::vector<int> degree(res.dedup.canonical_coords.size(), 0);
for (const auto& e : res.topo) {
    degree[e.x()]++;
    degree[e.y()]++;
}

// 度=0 或奇数 → 拓扑异常，报告异常点坐标
for (int i = 0; i < (int)degree.size(); ++i) {
    if (degree[i] == 0 || degree[i] % 2 != 0) {
        // 异常：记录坐标 res.dedup.canonical_coords[i] 并跳过本面
    }
}
// 合法度数：2（普通连接）或 4（曲面交叉点）
```

---

### 6.3 补充：外/内环识别（classify_loops）

对 `res.loops` 中每个环，将其上的规范点坐标投影到参数平面，计算有向面积，绝对值最大的为外环，其余为内环：

---

## 七、相交检测 API 调研

**文件**：`examples/samples/line_intersection_test.cpp`

```cpp
// 判断两段线段 [a,b] 与 [c,d] 是否相交（2D，UV 空间）
// 共享端点不算相交
bool JudgeFrontIntersection(
    const Args& configure,   // configure.JudgeIntersection_eps = 判断退化的 eps
    const int& a_id, const int& b_id, const int& c_id, const int& d_id,
    const vec2d& a, const vec2d& b, const vec2d& c, const vec2d& d);
```

**算法**：ToLeft 叉乘（`TiGER_GEOM_FUNC::orient2d` 鲁棒谓词）+ 退化情形（T形相交）处理。

**在 API 中的使用策略**：
- 对合并后的最终网格，提取所有三角形边
- 将 3D 坐标投影至某参考平面（或用 UV）
- 对边集做 AABB 粗筛，再对可能相交对做精确判断
- 若发现相交 → 触发全局缩尺寸重试

---

## 八、关键工具函数调研

### 8.1 mergeMesh

```cpp
// 合并多张面网格为一张（点去重，容差 tol）
Tiger_API void mergeMesh(
    const std::vector<TiGER::SurfaceMesh>& meshes,
    TiGER::SurfaceMesh& merged,
    double tol);
```

### 8.2 readGeometry（正式名 Read_Model / readGeometry）

```cpp
// 两种调用方式（等价，alias.h 中映射）
Tiger_API void readGeometry(
    const std::string& filename,
    TiGER::Geometry& geometry,
    const TiGER::readModelParameters& args);

// readModelParameters 常用参数
//   args.setheal(39);               // 几何修复级别
//   args.setdivideclosed_flag(true); // 分割闭合曲面
//   args.setgetname_flag(true);      // 获取零件名
```

### 8.3 Geometry 拓扑结构

```cpp
Geo.curves_                     // std::vector<shared_ptr<GeometryCurve>>
Geo.surfaces_                   // std::vector<shared_ptr<GeometrySurface>>
Geo.topo_surf_to_curves_        // std::vector<vector<int>>，第i面的边界曲线下标
// 收集第 i 面边界：
for (int j : Geo.topo_surf_to_curves_[i])
    sf_boundary[i].push_back(segments[j]);
```

### 8.4 writeMesh / readMesh

```cpp
Tiger_API void writeMesh(const std::string& filename, const TiGER::SurfaceMesh& mesh);
// 支持 .vtk 格式用于调试可视化
```

---

## 九、各模块组合使用建议

**推荐使用顺序（每个曲面）**：

```
1. endpoint_dedup::detect_loops(sf_boundary)
   └─ 修复 OCC 浮点端点误差（~1e-9 量级）
   └─ 返回 res.loops（闭环 id 序列）、res.dedup（规范点 + 拓扑边）
   └─ 若 !res.ok → 记录日志，跳过本面

2. 度数校验（自实现 degree_check）
   └─ 从 res.topo 计算每个规范点度数
   └─ 度=0 或奇数 → 报告异常（包含点坐标），跳过本面

3. 外/内环识别（自实现 classify_loops）
   └─ 将每个环的规范点投影到 UV 平面
   └─ 计算有向面积，绝对值最大 → 外环

4. 按算法优先级尝试面网格生成：
   a. PSurf_TGrid_AFT       (sf_boundary 平铺)
   b. PSurf_TGrid_Quadtree  (sf_boundary 平铺)
   c. PSurf_TGrid_STL       (sf_boundary 按外/内环分组 vector<vector<LineMesh>>)
   d. holeFilling_stub       (预留，当前直接跳过)

5. 失败判断：mesh.tris.empty() == true
```

**STL 算法边界转换**（利用 classify_loops 结果）：

```cpp
// AFT/DT 用平铺 vector<LineMesh>
// STL 需按环分组：外环放第 [0]组，每个内环各放一组
std::vector<std::vector<TiGER::LineMesh>> stl_boundary;
for (auto& li : loop_infos) {
    // 按环中 LineMesh 的首尾点匹配回原始 sf_boundary 中的条目
    std::vector<TiGER::LineMesh> group = build_group(li, sf_boundary);
    if (li.is_outer) stl_boundary.insert(stl_boundary.begin(), group);
    else             stl_boundary.push_back(group);
}
// 具体实现见 surface_mesh_api.hpp 中的 build_group() 辅助函数
```

---

## 十、风险与注意事项

| 风险 | 应对策略 |
|------|----------|
| OCC 端点浮点误差 | `endpoint_dedup::detect_loops` 修复端点，然后手动 `degree_check` 校验 |
| 度=0 或奇数的点 | 自实现的 `degree_check` 报告异常点坐标，上层跳过或重试 |
| AFT 对退化参数域失效 | 回退到 DT+Remesh（Quadtree），再回退到 STL |
| STL 边界输入格式不同 | 需将平铺边界重组为按环分组（见上方转换代码） |
| 相交检测开销 | 仅在全部面网格合并后执行一次；AABB 粗筛减少精确检测次数 |
| 尺寸缩小无限循环 | `max_size_retries` 硬上限（默认3次），超出后抛 `runtime_error` |
| Hole Filling 未实现 | 标记为 stub，记录 `[WARN] HoleFilling not implemented`，不计入失败次数 |

---

## 十一、文件结构规划

```
examples/
  utils/
    endpoint_dedup.hpp          ← 已有：端点去重 + DFS 寻环
    surface_mesh_api.hpp        ← 新增：本 API 主实现（header-only）
  src/
    test_surface_mesh_api.cpp   ← 新增：测试用例
  cmake/
    test_surface_mesh_api.cmake ← 新增：CMake 配置
```

**`surface_mesh_api.hpp` 内部结构**：

| 组件 | 说明 |
|------|------|
| `mesh_api::SurfaceMeshAPIParameters` | 参数结构体 |
| `mesh_api::detail::collect_boundary()` | 收集第 i 面边界 |
| `mesh_api::detail::try_aft()`          | 算法1封装 |
| `mesh_api::detail::try_dt_remesh()`    | 算法2封装 |
| `mesh_api::detail::try_stl_remesh()`   | 算法3封装 |
| `mesh_api::detail::try_hole_filling()` | 算法4（stub） |
| `mesh_api::detail::intersect_check()`  | 相交检测 |
| `mesh_api::generateSurfaceMesh()`      | 主 API |



