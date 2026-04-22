# dsurf_workflow 表面网格生成测试文档

> **测试文件**：`examples/src/test_surface_mesh.cpp`  
> **测试框架**：Catch2  
> **测试用例**：`surface mesh smoke suite [surface_mesh]`

---

## 目录

- [dsurf\_workflow 表面网格生成测试文档](#dsurf_workflow-表面网格生成测试文档)
  - [目录](#目录)
  - [1 模型分类与测试矩阵](#1-模型分类与测试矩阵)
    - [1.1 D 类：简单几何原始测试集](#11-d-类简单几何原始测试集)
    - [1.2 demo\_samples：标准工业参考模型](#12-demo_samples标准工业参考模型)
    - [1.3 A 类：复杂工业几何](#13-a-类复杂工业几何)
    - [1.4 B 类：复杂电路板](#14-b-类复杂电路板)
    - [1.5 C 类：中等复杂度 CAD](#15-c-类中等复杂度-cad)
    - [1.6 S 类：超大型工业几何](#16-s-类超大型工业几何)
    - [1.7 forTests：边界难例模型集](#17-fortests边界难例模型集)
  - [2 测试发现与结论](#2-测试发现与结论)
    - [2.1 成功路径分析](#21-成功路径分析)
    - [2.2 失败模式分析](#22-失败模式分析)
      - [失败模式 1：total intersection fail（最普遍）](#失败模式-1total-intersection-fail最普遍)
      - [失败模式 2：face generating fails（部分模型）](#失败模式-2face-generating-fails部分模型)
      - [失败模式 3：STL hang（长时间无响应）](#失败模式-3stl-hang长时间无响应)
    - [2.3 已知问题](#23-已知问题)
  - [3 扩展测试方法](#3-扩展测试方法)
    - [动态扫描整个目录](#动态扫描整个目录)
    - [纯 STL 模式对比测试](#纯-stl-模式对比测试)
    - [自定义尺寸策略测试](#自定义尺寸策略测试)
    - [预期结果基准](#预期结果基准)

---

## 1 模型分类与测试矩阵

### 1.1 D 类：简单几何原始测试集

> 目的：验证 API 在标准几何体上的基本正确性。均应无条件通过。

| 模型路径 | AFT/DT 结果 | STL 保底结果 | 备注 |
|----------|----------|--------------|------|
| `/CAD_TestSet/D_plane/D_plane.stp` | ✅ pass | — | 平面，最简情形 |
| `/CAD_TestSet/D_sphere_quarter/D_sphere_quarter.stp` | ✅ pass | — | 四分之一球面 |
| `/CAD_TestSet/D_cylinder_half/D_cylinder_half.stp` | ✅ pass | — | 半圆柱面 |
| `/CAD_TestSet/D_freesurface/D_freesurface.stp` | ✅ pass | — | 自由曲面 |

### 1.2 demo_samples：标准工业参考模型

> 目的：验证 API 在通用工业 CAD 模型上的可用性。均应通过。

| 模型路径 | AFT/DT 结果 | STL 保底结果 | 备注 |
|----------|----------|--------------|------|
| `/aerodynamic/A320/A320_Coms_cf.stp` | ✅ pass | ✅ STL pass | 空客 A320 气动外形 |
| `/aerodynamic/f6/f6_base_cf.stp` | ✅ pass | ✅ STL pass | F6 翼身组合体 |
| `/ship/kcs.step` | ✅ pass | ✅ STL pass | KCS 船体 |
| `/turbo/rotor67_L/rotor67_L.stp` | ✅ pass | ✅ STL pass | NASA Rotor67 涡轮转子 |

### 1.3 A 类：复杂工业几何

> 特征：多实体拼合、高曲率、数百个面，当前 API 普遍无法通过主网格生成。

| 模型路径 | AFT/DT 结果 | STL 保底结果 | 备注 |
|----------|----------|--------------|------|
| `/CAD_TestSet/A_sg/sg_cf.stp` | ❌ total intersection fail | ❌ STL hang | — |
| `/CAD_TestSet/A_chain/chain_cf.stp` | ❌ total intersection fail | ❌ 缓冲区溢出 | STL 内存占用异常过高 |
| `/CAD_TestSet/A_crankcse/crankcse_cf.stp` | ❌ surface generate fail (1 tries) | ❌ STL hang | 曲轴，面生成逐次失败 |
| `/CAD_TestSet/A_f16/f16-retate_add_cf_only.stp` | ❌ total intersection fail | ❌ STL hang | F-16 战机 |
| `/CAD_TestSet/A_circuit_board/amplify_comsol.stp` | ❌ total intersection fail | ❌ STL hang | Comsol 放大器板 |
| `/CAD_TestSet/A_engine/blades_cf.stp` | ❌ total intersection fail | ✅ STL pass | 发动机叶片，STL 保底成功 |

### 1.4 B 类：复杂电路板

| 模型路径 | AFT/DT 结果 | STL 保底结果 | 备注 |
|----------|----------|--------------|------|
| `/CAD_TestSet/B_circuit_board/ge.stp` | ❌ total intersection fail | ❌ STL hang | — |

### 1.5 C 类：中等复杂度 CAD

| 模型路径 | AFT/DT 结果 | STL 保底结果 | 备注 |
|----------|----------|--------------|------|
| `/CAD_TestSet/C_circuit_board/Shell_Fusion.stp` | ❌ total intersection fail | ✅ STL pass | Fusion 360 导出，STL 保底成功 |
| `/CAD_TestSet/C_Busbar/C_Busbar.stp` | ❌ total intersection fail | ❌ STL hang | 母线排 |

### 1.6 S 类：超大型工业几何

| 模型路径 | AFT/DT 结果 | STL 保底结果 | 备注 |
|----------|----------|--------------|------|
| `/CAD_TestSet/S_circuit_board/heat13freecad0310.stp` | ❌ many surfaces generate fail | ❌ STL hang | 大量面生成失败 |
| `/CAD_TestSet/S_LondonBridge/tower_box_cf.stp` | ❌ total intersection fail | ❌ STL hang | 伦敦塔桥塔柱 |

### 1.7 forTests：边界难例模型集

> 目的：验证重试策略（DT fallback、尺寸加密、STL 保底）对常规工程难以通过模型的有效性。

| 模型文件名（`/forTests/` 前缀省略） | 主流程结果 | 通过路径 | 备注 |
|--------------------------------------|-----------|----------|------|
| `00562409_...step_000(1).step` | ❌ AFT/DT: intersection fail (第4轮), STL pass | ✅ STL 保底 | DT Remesh 卡死，STL 正常 |
| `00565573_...step_000(1).step` | ❌ face generating fails | ✅ STL 保底 | — |
| `00565585_...step_011.step` | ✅ pass | ✅ 第1轮，DT fallback | 一次通过，DT 起作用 |
| `00566866_...step_091.step` | ✅ pass | ✅ 第1轮，DT fallback | 一次通过，DT 起作用 |
| `00568043_...step_002(1).step` | ✅ pass | ✅ 第2轮（尺寸加密） | 第1轮 intersection fail，加密后通过 |
| `00569816_...step_063(1).step` | ✅ pass | ✅ 第1轮，DT fallback | 一次通过，DT 起作用 |

---

## 2 测试发现与结论

### 2.1 成功路径分析

forTests 目录中的难例模型能够通过，主要依赖三种机制：

| 机制 | 成功模型数 | 说明 |
|------|-----------|------|
| STL 保底 | 2 个 | AFT/DT 全部失败后，使用 OCC 三角化+Remesh 生成保底网格 |
| DT fallback | 3 个 | AFT 失败时，DT+Remesh 单面生成成功，整体通过 |
| 尺寸加密重试 | 1 个 | 第1轮相交检测失败，全局加密后第2轮通过 |

**代表性案例**：`00568043_...step_002(1).step`

- 第1轮：生成成功但 total intersection fail；
- 全局加密至 70% 后，第2轮相交检测通过。
- **结论**：尺寸加密对几何面相交问题有明确效果，但并非万灵药（加密有时反而导致 AFT 生成失败）。

### 2.2 失败模式分析

#### 失败模式 1：total intersection fail（最普遍）

- **现象**：所有面均生成成功，但合并后全局相交检测失败。
- **涉及模型**：A/B/C/S 类大部分模型。
- **可能原因**：多面之间几何精度不足，相邻面网格的边界离散不对齐，导致穿插。
- **当前应对**：尺寸加密（最多 `max_scale_retries` 次），对复杂模型效果有限。

#### 失败模式 2：face generating fails（部分模型）

- **现象**：某些面（通常是高曲率或退化几何面）AFT 和 DT 均无法生成有效网格。
- **涉及模型**：`A_crankcse`、`00565573_...`、`S_circuit_board`。
- **可能原因**：面边界离散结果存在拓扑错误（悬挂链、自相交），AFT 和 DT 均对此高度敏感。

#### 失败模式 3：STL hang（长时间无响应）

- **现象**：进入 STL 兜底后， `TGrid_Opt` 长时间不返回。
- **涉及模型**：A/B/C/S 类大部分模型的 STL 保底阶段。
- **当前状态**：已知问题，无超时机制。

### 2.3 已知问题

| 问题 | 涉及模型 | 说明 |
|------| ---------|------|
| DT Remesh hang | `00562409_...`  | 略 |
| STL Remesh hang | A/B/C/S 多数 | 略 |
| STL Remesh 缓冲区溢出 | `A_chain`  | 结合以上说明Remesh存在问题 |
| total intersection fail 普遍 | A/B/C/S 多数  | 目前除了重复加密之外无有效解决办法，但重复加密效果有限 |

---

## 3 扩展测试方法

### 动态扫描整个目录

测试文件中预留了批量扫描 `forTests` 目录的代码，解除注释即可启用：

```cpp
// 动态添加 models/forTests 目录下的所有 step 模型
for (const auto& base_dir : {"../models", "../../models", "models"}) {
    fs::path test_dir(base_dir);
    test_dir /= "forTests";
    if (fs::exists(test_dir) && fs::is_directory(test_dir)) {
        for (const auto& entry : fs::directory_iterator(test_dir)) {
            if (fs::is_regular_file(entry.status())) {
                std::string ext_str = entry.path().extension().string();
                std::transform(ext_str.begin(), ext_str.end(), ext_str.begin(),
                    [](unsigned char c){ return std::tolower(c); });
                if (ext_str == ".step" || ext_str == ".stp") {
                    model_sub_paths.push_back("/forTests/" + entry.path().filename().string());
                }
            }
        }
        break;
    }
}
```

### 纯 STL 模式对比测试

```cpp
params.setuse_stl_only(true);  // 仅启用 STL 保底，快速验证保底结果
```

### 自定义尺寸策略测试

```cpp
params.setinitial_scale(std::pow(0.7, 3)); // 从第3轮加密力度开始，提前密化
params.setmax_scale_retries(3);             // 改为最多重试 3 次
```

### 预期结果基准

| 模型类别 | 当前状态 |
|----------|---------|
| D 类（4 个） |  ✅ 全部通过 |
| demo_samples（4 个） | ✅ 全部通过 |
| forTests（6 个） | ✅ 6/6（含2个STL保底） |
| A/B/C/S 类（12 个） |  ⚠ 仅 2/12 通过（均为STL保底） |


