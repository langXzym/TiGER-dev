# dsurf_workflow 表面网格生成接口文档

> **模块头文件**：`include/dsurf_workflow.h`  
> **命名空间**：`TiGER` / `TiGER::dsurf_workflow`

---

## 目录

- [dsurf\_workflow 表面网格生成接口文档](#dsurf_workflow-表面网格生成接口文档)
  - [目录](#目录)
  - [1 参数结构体 SurfaceMeshArgs](#1-参数结构体-surfacemeshargs)
    - [1.1 重试与尺寸缩放参数](#11-重试与尺寸缩放参数)
    - [1.2 算法开关](#12-算法开关)
    - [1.3 日志输出](#13-日志输出)
    - [1.4 子模块参数](#14-子模块参数)
  - [2 核心 API 函数](#2-核心-api-函数)
    - [2.1 generate\_surface\_mesh](#21-generate_surface_mesh)
  - [3 工作流内部机制](#3-工作流内部机制)
    - [3.1 自动尺寸函数生成](#31-自动尺寸函数生成)
    - [3.2 AFT/DT 主循环](#32-aftdt-主循环)
    - [3.3 STL 兜底流程](#33-stl-兜底流程)
  - [4 辅助子模块](#4-辅助子模块)
    - [4.1 endpoint\_dedup — 端点合并 （默认不启用）](#41-endpoint_dedup--端点合并-默认不启用)
      - [Plan A （默认）](#plan-a-默认)
      - [Plan B](#plan-b)
      - [说明](#说明)
    - [4.2 endpoint\_loop\_detect — 拓扑环检测](#42-endpoint_loop_detect--拓扑环检测)
  - [5 典型使用示例](#5-典型使用示例)
    - [最小用法](#最小用法)
    - [复杂场景推荐配置](#复杂场景推荐配置)
    - [STL 保底模式](#stl-保底模式)
  - [6 异常与错误处理](#6-异常与错误处理)


---

## 1 参数结构体 SurfaceMeshArgs

定义于 `include/dsurf_workflow/surface_mesh_parameters.h`，继承自 `APIPara`，所有设置项均通过链式 `set×××()` 方法配置。

### 1.1 重试与尺寸缩放参数

| 方法 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `setmax_scale_retries(n)` | `int` | `3` | 尺寸场加密重试的最大次数。每次失败后对相关曲线的尺寸乘以 `scale_factor`，最多重试 `n` 次。 |
| `setscale_factor(f)` | `double` | `0.7` | 每次重试时尺寸缩放的比率，须 `0 < f < 1`。值越小，加密越激进。 |
| `setinitial_scale(s)` | `double` | `1.0` | 首次生成时的全局尺寸缩放因子，须 `> 0`。可用于预先缩小初始网格尺寸。 |
| `setsize_fn(fn)` | `TiGER::SizingFunction` | 自动生成 | 自定义尺寸场函数；不设置则由 API 自动从 STL 包围盒推导。 |

**重试策略细节**

- 若某轮有**面生成失败**：仅对失败面的边界曲线按 `scale_factor` 加密（局部加密）。  
- 若**所有面生成成功但相交检测失败**：对所有曲线全局加密。  
- 重试 `max_scale_retries` 次后仍失败，进入 STL 兜底流程。

### 1.2 算法开关

| 方法 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `setuse_dt(b)` | `bool` | `true` | 启用 DT（Delaunay Triangulation）+Remesh 作为 AFT 失败时的备用算法。推荐开启以提升复杂面的成功率。 |
| `setuse_stl(b)` | `bool` | `true` | 启用 STL 三角化+Remesh 兜底流程。设为 `false` 可在确认不需要保底时快速失败。 |
| `setuse_stl_only(b)` | `bool` | `false` | 跳过 AFT/DT 主循环，直接使用 STL 三角化+Remesh 生成网格。适用于调试或测试场景。 |
| `setuse_dedup(b)` | `bool` | `false` | 启用端点去重（将距离极近的边界端点合并到同一坐标）。可改善边界连接质量。 |
| `setdedup_plan(p)` | `int` | `1` | 去重方案选择：`1` = Plan A（推荐），`0` = Plan B。 |

### 1.3 日志输出

```cpp
SurfaceMeshArgs& setlog(std::ostream* value);
std::ostream*    getlog() const;
```

- 默认输出到 `std::cerr`，可传入任意 `std::ostream*`（如 `std::ofstream`）重定向日志。  
- 日志前缀统一为 `[API]`，包含每次尝试的进度、各面生成结果、相交检测状态等。

### 1.4 子模块参数

以下参数供进阶调优，通常使用默认值即可。

| 方法 | 类型 | 说明 |
|------|------|------|
| `settess_args(a)` | `TiGER::generateStlParameters` | OCC 三角化（STL 兜底/尺寸函数生成）参数 |
| `setrepair_args(a)` | `TiGER::TMeshSurfParameter` | STL 修复参数（TGrid_Repair） |
| `setremesh_args(a)` | `TiGER::TMeshSurfRemeshParameter` | Remesh 参数（TGrid_Opt） |
| `setiso_args(a)` | `TiGER::IsotropicSurfaceParametersTri` | AFT 各向同性面网格参数 |

---

## 2 核心 API 函数

### 2.1 generate_surface_mesh

定义于 `include/dsurf_workflow/surface_mesh_runner.h`。

```cpp
namespace TiGER::dsurf_workflow {

bool generate_surface_mesh(
    TiGER::Geometry&    geometry,     // [in]     已读入的几何对象
    SurfaceMeshArgs&    sm_args,      // [in/out] 参数（含日志流）
    TiGER::SurfaceMesh& output_mesh   // [out]    输出面网格
);

} // namespace TiGER::dsurf_workflow
```

**参数**

| 参数 | 方向 | 说明 |
|------|------|------|
| `geometry` | in | 由 `TiGER::readGeometry()` 填充的几何体，须含至少一个曲面，否则抛异常。 |
| `sm_args` | in | 通过 `SurfaceMeshArgs` 配置的所有运行参数。 |
| `output_mesh` | out | 生成的面网格。即使函数返回 `false`，也会尽量填充最后一次合并结果，供调试查看。 |

**返回值**

| 返回值 | 含义 |
|--------|------|
| `true` | 所有面均生成成功，且全局三角面相交检测通过。 |
| `false` | 不可达（所有失败路径均通过抛出 `std::runtime_error` 报告）。 |

> **注意**：函数在无法生成有效网格时**抛出异常**而非返回 `false`。调用方须用 `try / catch` 包裹。`output_mesh` 在失败（相交检测失败但有网格）时仍会被赋值，可通过日志确认状态。

---

## 3 工作流内部机制

### 3.1 自动尺寸函数生成

若 `sm_args.getsize_fn()` 为空，流程如下：

1. 调用 `TiGER::tessellateGeometry()` 生成粗糙 STL；
2. 计算 STL 包围盒，取对角线长度 `D`；
3. 以离散 Voronoi 曲率 + 离散区域特征边为来源，构造背景网格尺寸场：
   - `hmax = D / 20`
   - `hmin = D / 1000`

### 3.2 AFT/DT 主循环

```
初始化：所有曲线 scale = initial_scale，所有面 needs_mesh = true

for attempt in [0, max_scale_retries]:
    1. 仅重新离散 scale 变化的曲线（增量更新）
    2. 若 use_dedup=true 且本轮有曲线变化 → 执行端点去重
    3. 为每个 needs_mesh 的面：
       a. 尝试 AFT（try_aft）
       b. AFT 失败 && use_dt=true → 尝试 DT+Remesh（try_dt_remesh）
       c. 仍失败 → 记入 failed_faces
    4. 若无 failed_faces → 合并所有面网格 → 全局相交检测
       - 通过 → 返回 true（成功）
       - 失败 → 全局加密所有曲线
    5. 有 failed_faces → 局部加密失败面的边界曲线
```

### 3.3 STL 兜底流程

当主循环耗尽重试次数后（且 `use_stl=true`）：

```
for attempt in [0, max_scale_retries]:
    1. 全局 STL 三角化（tessellateGeometry）
    2. TGrid_Repair：修复 STL
    3. TGrid_Opt（Remesh）：根据尺寸场重划分网格
    4. 全局相交检测
       - 通过 → 返回 true
       - 失败 → 缩小 scale，进入下一轮
```

若所有轮次均失败，抛出 `std::runtime_error`。

---

## 4 辅助子模块

### 4.1 endpoint_dedup — 端点合并 （默认不启用）

命名空间：`TiGER::dsurf_workflow::endpoint_dedup`

将所有曲线离散结果中距离极近的**端点**（首/尾节点）合并到同一坐标，消除因浮点误差导致的"假间隙"，改善 AFT 边界连接质量。

提供两种方案：
- **Plan A**（`dedup_plan=1`，：`dedupe_endpoints_plan_A()`  
- **Plan B**（`dedup_plan=0`）：`dedupe_endpoints_plan_B()`

返回 `DedupeResult`，包含合并容差、合并次数和详细合并记录。

#### Plan A （默认）

**作用域**：一次性对所有曲线的全部节点进行全局合并。

**实现思路**：
1. 将所有曲线的坐标点展开为一维数组 `flat_pts`，记录每个点所属曲线及位置索引；
2. 以最短线段长度的 50% 为自适应合并阈值 `eps`；
3. 用 **3D 空间哈希网格**（格子边长 = `eps`）对所有点建立索引，每个点只需检查相邻 $3\times3\times3 = 27$ 个格子中的点，复杂度约 $O(N)$；
4. 距离 < `eps` 的点对通过**并查集**合并，记录合并日志；
5. 写回：所有属于同一分量的点统一取分量代表点坐标；
6. **后验检查**：对每个面依次执行拓扑环检测（`detect_loops`）和边界自相交检测（`check_boundary_self_intersection`），任一失败则立即返回 `check_ok=false`。

#### Plan B

**作用域**：逐面处理，仅对每个面的边界曲线**端点**（首/尾节点）进行合并；但通过全局 ID 映射保证跨面的坐标同步。

**实现思路**：
1. 在函数入口用 `topoMap::init_global_map` 为所有曲线的所有节点建立**全局 ID 映射**（每个节点分配唯一整数 ID），并创建覆盖全部节点的全局并查集；
2. 计算自适应阈值 `eps`（最短线段长度的 50%）；
3. **逐面**迭代（按 `topo_surf_to_curves_` 遍历每个面）：
   - 为该面构建局部 `topoMap`（含局部↔全局 ID 映射）；
   - 收集该面所有边界曲线的端点（首/尾节点）；
   - $O(E^2)$ 暴力配对：距离 < `eps` 的端点对，通过并查集合并，同时调用 `topoMap::coord_write` 把合并后坐标**同步回全局 ID 映射**；
   - **强制合并兜底**：若某端点在 `eps` 内完全找不到邻居，仍将其与全局最近邻强制合并并打印警告；
   - 对仍未被合并的端点（既超 eps 又唯一）打印警告；
   - **第一轮后验检查**：立即对本面执行环检测 + 边界自相交检测，任一失败返回 `check_ok=false`；
4. 所有面处理完毕后，用全局合并后的坐标重建每个面的边界，**第二轮后验检查**：再次对所有面执行环检测 + 自相交检测；
5. 将全局映射中合并后的最终坐标写回原 `boundaries`。

#### 说明
Plan A采用温和的坐标合并策略，Plan B则采用激进的坐标合并策略。
目前，Plan A 启用时，不论后验检查是否通过，都会将合并坐标写回，而Plan B则仅在后验检查通过时才写回。
后验检查如果没有通过，代码将继续运行，不会抛出异常。


### 4.2 endpoint_loop_detect — 拓扑环检测

命名空间：`TiGER::dsurf_workflow::endpoint_loop_detect`

基于端点去重结果，构建曲线端点拓扑图，检测：
- **完整环**（`loops`）：合法的面边界环路；
- **悬挂链**（`dangling_chains`）：不构成闭合环的曲线片段（预示边界有断裂）；
- **重复拓扑边**（`duplicate_topo_edges`）：图中出现多条相同规范端点对的边（预示几何退化）。

`LoopDetectionResult::ok` 为 `false` 时，可通过 `dump_loop_fail_diag()` 输出详细诊断日志，包含各链/环坐标序列及自由端距离分析。

## 5 典型使用示例

### 最小用法

```cpp
#include "dsurf_workflow.h"
#include "liwgeom/geometry_interface_occ.h"

TiGER::Geometry geometry;
TiGER::readModelParameters read_args;
TiGER::readGeometry("model.stp", geometry, read_args);

TiGER::SurfaceMeshArgs params;
// 使用默认参数即可运行

TiGER::SurfaceMesh output_mesh;
try {
    bool ok = TiGER::dsurf_workflow::generate_surface_mesh(geometry, params, output_mesh);
    // ok == true 代表无相交的完整面网格
} catch (const std::exception& e) {
    // 所有失败路径均通过异常上报
}
```

### 复杂场景推荐配置

```cpp
TiGER::SurfaceMeshArgs params;
params.setmax_scale_retries(3)   // 重试 3 次（+初始共4轮）
      .setscale_factor(0.7)       // 每次缩小至 70%
      .setuse_dt(true)            // 启用 DT 备用算法
      .setlog(&my_log_stream);    // 重定向日志到文件

// 自定义尺寸场（可选）
params.setsize_fn([](double x, double y, double z) {
    return size;
});
```

### STL 保底模式

```cpp
TiGER::SurfaceMeshArgs params;
params.setuse_stl_only(true); // 跳过 AFT/DT，直接 STL + Remesh
```

---

## 6 异常与错误处理

`generate_surface_mesh` 在以下情况抛出 `std::runtime_error`：

| 原因 | 抛出时机 |
|------|---------|
| `geometry.surfaces_` 为空 | 进入 `generate()` 后立即检查 |
| `use_stl=false` 且主循环全部失败 | 主循环退出后 |
| STL 兜底的所有尝试均失败 | 兜底循环退出后 |
| STL + Remesh 均生成空网格 | 每轮兜底尝试结束 |

**推荐调用模式**：

```cpp
try {
    bool ok = TiGER::dsurf_workflow::generate_surface_mesh(geometry, params, output_mesh);
    if (ok) {
        // 正常路径：网格已生成且无相交
    }
} catch (const std::exception& e) {
    // 处理错误：记录 e.what()，检查日志流获取详细原因
}
```

> **提示**：相交检测失败不会触发异常，函数会继续重试或进入 STL 兜底。只有**完全无法生成网格**时才会抛出异常。即使抛出异常，`output_mesh` 中可能保有最后一次合并的（含相交的）中间结果，可用于调试。






```cpp
using SizingFunction = std::function<double(const double& x, const double& y, const double& z)>;
```

接受三维坐标，返回该点的目标网格尺寸（单位与模型一致）。  
若调用时不通过 `SurfaceMeshArgs::setsize_fn()` 提供，API 将**自动**基于 STL 包围盒和曲率场生成默认尺寸函数（`hmax = diagonal/20`，`hmin = diagonal/1000`）。



`dsurf_workflow` 是 TiGER 库中**表面三角网格生成**的高层工作流模块。它封装了以下完整流程：

| 阶段 | 说明 |
|------|------|
| 尺寸函数生成 | 若用户未提供，自动从 STL 包围盒曲率分析中生成全局尺寸场 |
| 曲线离散 | 按尺寸场对几何曲线进行离散，得到边界线段 |
| 端点去重 | 对边界线段端点进行拓扑对齐（可选） |
| 面网格生成 | 先尝试 AFT（推进波前法），失败时可回退至 DT+Remesh |
| 全局相交检测 | 生成后检查面网格中是否存在三角面相互穿插 |
| STL 兜底 | 若主循环全部失败，使用 OCC 三角化+Remesh 保底 |
| 尺寸加密重试 | 检测失败时按 `scale_factor` 缩小尺寸场，最多重试 `max_scale_retries` 次 |

