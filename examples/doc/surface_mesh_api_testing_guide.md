# 面网格生成 API 测试开发说明书

> 版本：2026-03-11  
> 覆盖范围：`examples/src/test_surface_mesh_api.cpp`、`examples/utils/endpoint_dedup.hpp`、`examples/utils/surface_mesh_utils.hpp`

---

## 目录

1. [项目背景](#1-项目背景)
2. [构建与运行](#2-构建与运行)
3. [当前测试框架概览](#3-当前测试框架概览)
4. [已完成的修复与验证](#4-已完成的修复与验证)
5. [面网格 API 可用性测试方案](#5-面网格-api-可用性测试方案)
   - 5.1 [测试模型清单及难度分级](#51-测试模型清单及难度分级)
   - 5.2 [边界自交检测专项测试](#52-边界自交检测专项测试)
   - 5.3 [内外环识别测试](#53-内外环识别测试)
   - 5.4 [尺寸场自适应重试路径测试](#54-尺寸场自适应重试路径测试)
   - 5.5 [人工构造劣质场景测试](#55-人工构造劣质场景测试)
6. [测试断言设计原则](#6-测试断言设计原则)
7. [日志与调试输出约定](#7-日志与调试输出约定)
8. [已知限制与未来方向](#8-已知限制与未来方向)

---

## 1. 项目背景

本项目在 TiGER 网格库之上封装了一套面网格生成 API，主要流程如下：

```
读取几何模型（STEP/SAT）
    ↓
估算或接受外部尺寸场
    ↓
离散所有几何曲线（PCurve_LGrid_Legacy）
    ↓
端点去重（endpoint_dedup::dedupe_endpoints）
    ↓
绕环检测，含悬挂边识别（endpoint_dedup::detect_loops）
    ↓
边界自交检测（surface_mesh_utils::check_boundary_self_intersection）
    ↓
逐曲面生成面网格：AFT → DT+Remesh（依次回退）
    ↓
面内相交检测（check_face_self_intersection）
    ↓
合并总面网格 + 总面相交检测（check_total_intersection）
    ↓
失败则缩小尺寸场重试（最多 max_scale_retries 次）
```

核心头文件：

| 文件 | 职责 |
|------|------|
| `utils/endpoint_dedup.hpp` | 端点去重、绕环 DFS、悬挂边检测、自闭合环识别 |
| `utils/surface_mesh_utils.hpp` | 四种网格算法封装、相交检测、内外环识别 |
| `src/test_surface_mesh_api.cpp` | 面网格 API 主流程 + Catch2 测试 |
| `src/test_dedup.cpp` | 端点去重专项测试（含纯合成 + 真实模型） |

---

## 2. 构建与运行

### 2.1 环境准备

当前仓库已经在 VS Code 工作区中预置了以下配置：

- `.vscode/settings.json`：给新开的集成终端自动注入运行时 PATH
- `.vscode/tasks.json`：提供 `surface_mesh_api` 与 `base_dedup` 的 configure/build/run 任务
- `.vscode/launch.json`：提供 F5 调试配置

因此，如果**在 VS Code 集成终端、任务或 F5 调试**里运行，一般**不需要再手工配置 PATH**。

只有在以下场景才需要手工设置环境变量：

- 使用外部 PowerShell / cmd 终端运行 exe
- 使用旧终端窗口，且该终端是在 `.vscode/settings.json` 更新前打开的
- 脱离 VS Code 单独执行 `examples/build/Release/*.exe`

手工设置方式如下：

```powershell
$env:PATH = "D:\integration\bin;" +
            "D:\integration\extern\cgns\bin;" +
            "D:\integration\extern\opencascade\bin;" +
            "D:\integration\extern\gmp\bin;" +
            $env:PATH
```

### 2.2 VS Code 推荐工作流

#### 2.2.1 修改代码后如何编译运行

普通 C++ 代码修改后，通常**不需要重新执行 CMake Configure**。

推荐直接使用 VS Code 任务：

- `surface_mesh_api: build and run`：编译并运行面网格 API 测试
- `base_dedup: build and run`：编译并运行端点去重测试

使用方式：

1. 按 `Ctrl+Shift+P`
2. 输入 `Tasks: Run Task`
3. 选择对应任务

如果你只想编译，不想立刻运行：

- 按 `Ctrl+Shift+B` 可直接执行默认构建任务 `surface_mesh_api: build Release`
- 或在任务列表中手动选择 `surface_mesh_api: build Release` / `base_dedup: build Release`

#### 2.2.2 什么时候需要重新 Configure

只有在以下情况才需要重新执行 Configure：

- 修改了 `examples/CMakeLists.txt`
- 修改了 `examples/cmake/*.cmake`
- 新增或删除了源文件，导致 target 源文件列表发生变化
- 修改了生成器、平台或工具链设置

这时请使用：

- `surface_mesh_api: configure, build and run`
- `base_dedup: configure, build and run`

#### 2.2.3 F5 调试

VS Code 已配置好以下调试入口：

- `Debug surface_mesh_api`
- `Debug base_dedup`
- `Debug surface_mesh_api (filtered)`
- `Debug base_dedup (filtered)`

使用方式：

1. 打开“运行和调试”面板
2. 选择对应配置
3. 按 `F5`

调试配置会在启动前自动执行对应的 `build Release` 任务，然后以带运行时 PATH 的环境启动可执行文件。

#### 2.2.4 运行指定测试

仓库当前使用 Catch2，支持通过“测试名”或“标签表达式”过滤测试。

推荐使用以下任务：

- `surface_mesh_api: build and run filtered test`
- `base_dedup: build and run filtered test`

执行任务时，VS Code 会弹出输入框，要求输入 Catch2 过滤表达式。常见写法如下：

```text
surface mesh api
[dedup][unit]
[dedup][loop][ship]
dedup: dangling edge detection
~[test_remesh]
```

说明：

- 输入完整测试名时，通常只匹配一个 `TEST_CASE`
- 输入标签时，可能匹配多个测试
- `~[tag]` 表示排除某个标签

如果要调试指定测试，请使用：

- `Debug surface_mesh_api (filtered)`
- `Debug base_dedup (filtered)`

它们会在 F5 前弹出输入框，要求输入同样的过滤表达式。

### 2.3 终端手工流程（兼容旧方式）

如果仍希望沿用手工 PowerShell 命令，可以按下面方式执行。

### 2.3.1 CMake 配置与编译

```powershell
# 在 examples/build 目录下执行
cd D:\integration\examples\build

# 重新 Configure（源文件路径变动后必须执行）
cmake .. -G "Visual Studio 17 2022" -A x64

# 编译指定目标（MSBuild 路径视 VS 安装而定）
$msbuild = &"${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" `
    -latest -requires Microsoft.Component.MSBuild `
    -find "MSBuild\**\Bin\MSBuild.exe" | Select-Object -First 1

# 编译 base_dedup（端点去重测试）
& $msbuild base_dedup.vcxproj /p:Configuration=Release /p:Platform=x64 /v:minimal

# 编译 surface_mesh_api（面网格生成测试）
& $msbuild surface_mesh_api.vcxproj /p:Configuration=Release /p:Platform=x64 /v:minimal
```

等价的 CMake 构建写法如下，也可直接在任意目录执行：

```powershell
cmake --build D:\integration\examples\build --config Release --target base_dedup
cmake --build D:\integration\examples\build --config Release --target surface_mesh_api
```

### 2.3.2 运行测试

```powershell
cd D:\integration\examples\build\Release

# 运行全部测试，输出详细信息
.\base_dedup.exe --reporter console -s

# 只运行指定标签的测试
.\base_dedup.exe --reporter console "[dedup][unit]"
.\base_dedup.exe --reporter console "[dedup][loop][ship]"

# 只运行指定测试名
.\base_dedup.exe --reporter console "dedup: dangling edge detection"

# 运行面网格 API 测试
.\surface_mesh_api.exe --reporter console -s

# 运行指定测试名
.\surface_mesh_api.exe --reporter console -s "surface mesh api"
```

Catch2 常用参数：

| 参数 | 含义 |
|------|------|
| `--reporter console` | 控制台格式输出 |
| `-s` / `--success` | 显示通过的断言 |
| `"[tag]"` | 按标签过滤 |
| `--durations yes` | 显示每个 TEST_CASE 耗时 |

### 2.4 日志文件

运行后在 `examples/log/` 目录下生成：

- `dedup_unit.log`：外方环+内方孔单元测试的合并详情
- `dedup_ship.log`：KCS 船体模型每个面的绕环检测结果

---

## 3. 当前测试框架概览

### 3.1 `test_dedup.cpp` 中的测试用例

| TEST_CASE | 标签 | 说明 |
|-----------|------|------|
| `endpoint dedup unit` | `[dedup][unit]` | 外方环+内方孔，人工 1e-9 偏差，验证基础去重+DFS |
| `tiger dedup loop check` | `[dedup][loop][ship]` | KCS 船体完整模型，所有面绕环检测 |
| `tiger 1.5 base` | `[test_remesh]` | KCS 船体 AFT 面网格生成（允许部分失败） |
| `dedup: single self-closing curve` | `[dedup][unit][self-closing]` | 单条自闭合曲线，验证问题1修复 |
| `dedup: self-closing + open triangle` | `[dedup][unit][self-closing]` | 自闭合圆孔+三角外环，2环混合场景 |
| `dedup: dangling edge detection` | `[dedup][unit][dangling]` | 三角形+1条悬挂边，验证问题3修复 |
| `dedup: disconnected graph` | `[dedup][unit]` | 拓扑断开，期望 ok=false |

### 3.2 `test_surface_mesh_api.cpp` 中的测试用例

| TEST_CASE | 说明 |
|-----------|------|
| `surface mesh api` | KCS 船体完整面网格生成流水线，含自动尺寸场、重试机制 |

---

## 4. 已完成的修复与验证

以下三个问题在代码中已修复并通过自动化测试验证：

### 问题 1：自闭合曲线假阴性

- **根因**：`dedupe_endpoints` 原先跳过同一 LineMesh 首尾配对，`build_topo_edges` 跳过 `a==b` 的边，导致圆/椭圆等自闭合曲线从 DFS 中消失，`loops.empty()` 误判失败。
- **修复**：去掉跳过条件，在 `detect_loops` 步骤2a 前置识别自闭合曲线（`canonical_id[2*i] == canonical_id[2*i+1]`），直接以 `{id}` 单节点列表加入 `loops`，不参与 DFS。
- **验证用例**：`dedup: single self-closing curve`、`dedup: self-closing + open triangle`。

### 问题 2：UV 投影初值不稳定

- **根因**：`check_boundary_self_intersection` 中每个点均从全局固定 `hint_center` 出发做反投影，当曲面 UV 域不包含 `{0,0}` 时（如 `[1.0, 2.0]×[1.0, 2.0]` 的 NURBS），迭代初值偏差导致投影结果错误，可能误判相交或漏判相交。
- **修复**：改为连续投影链，每个点的 UV 结果作为下一个点的 hint，`prev_uv` 跨 LineMesh 延续。`classify_loop_orientations` 中采用相同策略。
- **验证**：需要含非原点 UV 域的自由曲面模型（见第5.2节）。

### 问题 3：悬挂边漏检

- **根因**：`detect_loops` 只验证"存在环"而非"所有拓扑边都入环"，悬挂边被静默忽略。
- **修复**：在 DFS 后从所有闭环提取无向边集合，与 `topo` 对比，未入环的边记入 `dangling_edge_indices`，`ok=false`。
- **验证用例**：`dedup: dangling edge detection`。

---

## 5. 面网格 API 可用性测试方案

### 5.1 测试模型清单及难度分级

所有模型位于 `examples/models/CAD_TestSet/`，建议按以下顺序逐步推进：

#### 第一梯队：基础验证（用于验证完整流水线）

| 模型 | 路径 | 曲面类型 | 测试目的 |
|------|------|----------|----------|
| D_plane | `D_plane/D_plane.stp` | 平面 | 最简场景，UV 投影线性，相交检测结果完全可预期 |
| D_sphere_quarter | `D_sphere_quarter/D_sphere_quarter.stp` | 球面（1/4） | 3 面 3 曲线，验证 AFT 基础路径 |
| D_cylinder_half | `D_cylinder_half/D_cylinder_half.stp` | 半圆柱 | 周期参数空间，验证 UV 投影在周期域的行为 |

#### 第二梯队：标准工程模型（验证鲁棒性）

| 模型 | 路径 | 测试目的 |
|------|------|----------|
| D_freesurface | `D_freesurface/D_freesurface.stp` | 自由曲面 NURBS，验证问题2修复（UV 域非原点） |
| A_crankcse | `A_crankcse/crankcse_cf.stp` | 复杂机械件，已知 OCC 端点误差 ~8.55e-7m，验证 eps 阈值 |
| A_chain | `A_chain/` | 多零件装配，验证多面拓扑正确性 |
| S_dam | `S_dam/` | 薄壁模型，可能有高纵横比面 |

#### 第三梯队：极端场景（验证边缘情况）

| 模型 | 路径 | 测试目的 |
|------|------|----------|
| `edge-gap.stp` | `CAD_TestSet/edge-gap.stp` | **专门验证边缘间隙**，直接考验 `dedupe_endpoints` 阈值设计是否覆盖真实 CAD 间隙 |
| A_f16 | `A_f16/` | 大型复杂曲面集，验证自动重试机制 |
| A_spaceshuttle | `A_spaceshuttle/` | 航天模型，可能含自由曲面+尖角，测试算法降级（AFT 失败后走 DT+Remesh） |

#### 推荐的 TEST_CASE 模板

```cpp
TEST_CASE("surface mesh api: D_plane", "[api][D_plane]")
{
    const std::string model_path = find_first_existing_path({
        "../models/CAD_TestSet/D_plane/D_plane.stp",
        "../../models/CAD_TestSet/D_plane/D_plane.stp"
    });
    if (model_path.empty()) { WARN("Model not found, skip."); return; }

    surface_mesh_utils::SurfaceMeshAPIParams params;
    params.max_scale_retries = 2;
    params.scale_factor      = 0.7;
    TiGER::SurfaceMesh output;

    const bool ok = generate_surface_mesh_api(model_path, nullptr, params, output);

    REQUIRE(ok);
    REQUIRE(output.tris.size() > 0);
    // 可选：依据模型预期的三角形数量范围做断言
    // CHECK(output.tris.size() > 100);
}
```

---

### 5.2 边界自交检测专项测试

`check_boundary_self_intersection` 目前缺少专项测试。推荐在 `test_dedup.cpp` 或新文件中增加以下用例（需要真实曲面对象，建议用 `D_plane.stp` 的第 0 个面）：

#### 用例 A：合法四边形边界 → 期望返回 true

```cpp
// 加载 D_plane.stp → 取 Geo.surfaces_[0]
// 构造 4 条边组成的正方形边界
// 期望：check_boundary_self_intersection 返回 true
```

#### 用例 B：X 形相交边界 → 期望返回 false

```cpp
// 在同一平面上构造两条交叉线段（UV 平面内明确相交）
// 期望：check_boundary_self_intersection 返回 false
```

#### 用例 C：共享端点的相邻线段 → 期望返回 true（不误报）

```cpp
// 三角形 3 条边，相邻边共享端点
// 期望：不因端点重合判为相交，返回 true
```

#### 用例 D：退化共线线段 → 验证 on_seg 逻辑

```cpp
// 一条线段的端点落在另一条线段内部（几何退化）
// 期望：返回 false
```

---

### 5.3 内外环识别测试

`classify_loop_orientations` 目前没有自动化测试，建议增加：

#### 纯合成测试（不需要几何文件）

由于 `classify_loop_orientations` 需要 `TiGER::GeometrySurface`，最轻量的方法是用 `D_plane.stp` 中的平面曲面（UV 投影是线性的），在 3D 空间中构造明确具有内外环关系的边界。

#### 验证逻辑：

```
外方环（逆时针，UV 面积 > 0） → LoopType::Outer
内方孔（顺时针，UV 面积 < 0） → LoopType::Inner
```

期望断言：

```cpp
auto types = surface_mesh_utils::classify_loop_orientations(res, surface);
// 面积最大的是外环
int outer_count = std::count(types.begin(), types.end(), LoopType::Outer);
int inner_count = std::count(types.begin(), types.end(), LoopType::Inner);
REQUIRE(outer_count == 1);
REQUIRE(inner_count == 1);
```

---

### 5.4 尺寸场自适应重试路径测试

当前主流程有最多 `max_scale_retries` 次缩小尺寸场重试，这条路径缺乏主动测试。

#### 测试思路：人为制造"第一次尺寸过大必然失败"的场景

```cpp
// 给定一个故意过大的尺寸场（目标尺寸 = 整个模型的对角线长度 × 10），
// 使第一次离散几乎只有每条曲线 2 个点，必然触发 AFT failure。
// 设置 max_scale_retries=3, scale_factor=0.3（激进缩小），验证最终能否成功。
TiGER::SizingFunction huge_fn = [](const double&, const double&, const double&) {
    return 1e6; // 故意过大
};
params.max_scale_retries = 3;
params.scale_factor = 0.3;
const bool ok = generate_surface_mesh_api(model_path, huge_fn, params, output);
// D_plane 等简单模型在充分缩小后应能成功
REQUIRE(ok);
```

#### 同时验证重试计数逻辑：

通过埋入全局计数器或检查输出日志中 `[API] Retry` 出现次数，确认确实发生了重试。

---

### 5.5 人工构造劣质场景测试

这类测试直接构造边界问题，不依赖外部模型文件，运行速度快，适合 CI 集成。

#### 场景 A：故意相交的边界线段（触发 check_boundary_self_intersection 失败）

在 `test_surface_mesh_api.cpp` 中的辅助函数层调用 `check_boundary_self_intersection`，传入人工构造的交叉线段，验证返回 false 并且 API 进入重试分支（或失败）。

#### 场景 B：边界仅有 1 个点的退化 LineMesh

```cpp
// LineMesh 的 coord 只有 1 个点（极端退化），
// 期望流水线不崩溃，gracefully 返回 false 或跳过该面。
```

#### 场景 C：空曲面列表

```cpp
// readGeometry 成功但 Geo.surfaces_.empty()
// API 应立即返回 false 并输出明确错误信息（已有实现，验证其正确性）
```

#### 场景 D：单曲面单自闭合边界（如完整球面的一个极区）

这是修复问题1后需要在集成层面验证的场景：找到或合成一个面的边界只有 1 条自闭合曲线（圆），驱动完整 API 流水线，期望 `detect_loops` 通过（`ok=true, 1 self-closing loop`），并且随后的 AFT 或 DT 能成功网格化。

---

## 6. 测试断言设计原则

### 6.1 断言分级

```
REQUIRE(...)   → 致命断言，失败即停止当前 TEST_CASE
CHECK(...)     → 非致命断言，允许继续执行（适合收集多个失败信息）
WARN(...)      → 仅警告，不影响 pass/fail（适合"文件不存在，跳过"）
```

### 6.2 面网格质量断言项

除基础的 `ok == true` 和 `tris.size() > 0` 之外，可以根据模型预期追加以下质量断言：

```cpp
// 三角形数量在合理范围内
CHECK(output.tris.size() > lower_bound);
CHECK(output.tris.size() < upper_bound);

// 无重复三角形（简单 set 检测）
std::set<std::array<int,3>> tri_set;
for (auto& t : output.tris) {
    auto key = t; std::sort(key.begin(), key.end());
    CHECK(tri_set.insert(key).second == true);
}

// 顶点坐标有限（无 NaN/Inf）
for (const auto& v : output.coord)
    for (double c : v) CHECK(std::isfinite(c));

// 相交检测通过（调用 TGrid_IntersectionCheck）
TiGER::discrete_geometry_repair::IntersectionInfo int_info;
TiGER::discrete_geometry_repair::TGrid_IntersectionCheck(output, int_info);
CHECK(int_info.int_pairs.empty());
```

### 6.3 针对真实模型的可接受失败率

对于复杂模型（如船体），AFT 可能对少数面失败属正常现象。建议采用"允许失败率"断言：

```cpp
const double max_fail_rate = 0.05; // 允许 5% 的面失败
REQUIRE(failed_faces <= static_cast<int>(total_faces * max_fail_rate));
```

---

## 7. 日志与调试输出约定

### 7.1 API 层日志前缀

| 前缀 | 含义 |
|------|------|
| `[API] Model loaded:` | 模型读取成功 |
| `[API] Auto sizing:` | 自动估算尺寸场 |
| `[API] Retry N:` | 第 N 次缩小尺寸场重试 |
| `[API] Preprocess passed` | 绕环检测 + 边界自交检测通过 |
| `[API] Preprocess failed` | 预处理失败，将重试 |
| `[API]   Face i OK via AFT` | 第 i 个面 AFT 成功 |
| `[API]   Face i OK via DT+Remesh` | 第 i 个面 DT+Remesh 成功 |
| `[API] Total intersection check passed` | 合并后无总面相交 |

### 7.2 调试 VTK 输出

测试运行后会在当前目录生成以下 VTK 文件：

| 文件 | 含义 |
|------|------|
| `output_surface_face_i_attempt_j.vtk` | 第 j 次尝试中第 i 个面的网格 |
| `output_surface_mesh.vtk` | 最终合并的总面网格 |
| `test_AFT_Tri_output.vtk` | `tiger 1.5 base` 测试的 AFT 输出 |

建议用 ParaView 或 VisIt 打开 VTK 文件做可视化验证：
- 检查三角形是否覆盖几何面
- 检查是否存在明显穿透或翻转
- 检查边界附近的网格质量（边界贴合度）

---

## 8. 已知限制与未来方向

### 8.1 当前限制

| 限制 | 说明 |
|------|------|
| 算法 3/4 为空桩 | `try_stl_remesh` 和 `try_hole_filling_remesh` 函数体为空，永远返回 false，主循环只有 AFT 和 DT+Remesh 两条路径 |
| 单自闭合曲线内外环 | `classify_loop_orientations` 中 `sz < 3` 的自闭合环返回 `Unknown`，无法判断绕向，对孤立圆面的内外环识别无效（需要面积法以外的补充策略） |
| UV 周期域 | `check_boundary_self_intersection` 的 UV 投影在周期曲面（圆柱、圆锥）上可能因参数跳变导致线段端点映射到错误的周期分支，目前未处理 |
| 大规模模型性能 | 悬挂边检测（`std::set<pair<int,int>>`）和 DFS `unique_loops`（`std::set<vector<int>>`）对 N > 1000 条曲线的面可能较慢，但工程实践中单面曲线数极少超过 100 条 |

### 8.2 建议的后续开发方向

1. **实现算法 3（STL+Remesh）**：`tessellateGeometry` 生成全局粗 STL，按 `regions` 提取单面部分，再走 `TGrid_Opt` 优化。这是当前 AFT 和 DT 都失败时的重要兜底路径。

2. **实现算法 4（Hole-Filling+Remesh）**：对 DT 产生的有孔网格调用 `TGrid_Repair` 填孔，再优化。适用于极端凹曲面。

3. **增加网格质量评估输出**：在成功返回后输出最小角、最大纵横比、最大翻转率等统计指标，为后续调优提供量化基础。

4. **参数自动调优**：`scale_factor` 和 `max_scale_retries` 目前固定传入，可以根据模型复杂度（面数、曲线数、最大曲率）自动推荐合理初始值。

5. **周期曲面 UV 处理**：在 `check_boundary_self_intersection` 中检测曲面是否为周期曲面，若是则在计算 UV 段前做周期展开（unfolding），避免 UV 线段跨越周期边界。
