# Surface Mesh API 接口说明

## 1. 目标与范围

本文档说明 [examples/utils/surface_mesh_api.hpp](examples/utils/surface_mesh_api.hpp) 中对外可用的表面网格生成接口，重点包括：

- 入口函数与类接口
- 参数语义
- 日志与异常行为
- 与 Catch2 的推荐用法

该接口用于测试/示例场景下的表面网格生成流程封装，不直接替代底层几何与网格库接口。

## 2. 命名空间

- 命名空间：`surface_mesh_api_test_utils`

## 3. 主要类型

### 3.1 SurfaceMeshApiException

- 定义位置：[examples/utils/surface_mesh_api.hpp](examples/utils/surface_mesh_api.hpp)
- 继承：`std::runtime_error`
- 用途：在生成失败时抛出，异常消息中包含失败原因和日志缓冲区

主要成员：

- `const std::string& log_buffer() const noexcept`
  - 返回完整日志缓冲区，便于测试和落盘

## 4. 运行器类接口

### 4.1 SurfaceMeshApiRunner 构造

```cpp
explicit SurfaceMeshApiRunner(
    const std::string& output_dir = "../output",
    std::string* out_log = nullptr);
```

参数说明：

- `output_dir`：输出目录。用于中间诊断文件和最终网格输出。
- `out_log`：可选日志接收指针。若非空，成功/失败都会写入日志文本。

### 4.2 generate（输入 Geometry）

```cpp
bool generate(
    TiGER::Geometry& geometry,
    const TiGER::SizingFunction& size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh& output_mesh);
```

参数说明：

- `geometry`：已加载的几何对象。
- `size_fn_in`：尺寸场函数。传空时会自动估计并构造自适应尺寸场。
- `params`：API 参数（重试次数、缩放因子、容差等）。
- `output_mesh`：成功时返回合并后的表面网格。

返回值与异常：

- 成功：返回 `true`。
- 失败：不返回 `false`，而是抛出 `SurfaceMeshApiException`。

### 4.3 generate（输入模型路径）

```cpp
bool generate(
    const std::string& model_path,
    const TiGER::SizingFunction& size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh& output_mesh);
```

行为与上一个重载一致，区别是内部先读模，再调用 Geometry 版本。

### 4.4 log_buffer

```cpp
std::string log_buffer() const;
```

- 返回当前运行器内部日志缓冲。
- 建议用于成功场景下保存完整过程日志。

## 5. 便捷函数接口

头文件提供两组同名包装函数，内部会构造 `SurfaceMeshApiRunner`：

```cpp
bool generate_surface_mesh_api(
    TiGER::Geometry& geometry,
    const TiGER::SizingFunction& size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh& output_mesh,
    const std::string& output_dir = "../output",
    std::string* out_log = nullptr);

bool generate_surface_mesh_api(
    const std::string& model_path,
    const TiGER::SizingFunction& size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh& output_mesh,
    const std::string& output_dir = "../output",
    std::string* out_log = nullptr);
```

建议：

- 需要复用同一配置、读取 `log_buffer()` 时，用 `SurfaceMeshApiRunner` 类。
- 只需一次调用时，用便捷函数。

## 6. 日志与异常语义

### 6.1 日志来源

接口内部将流程输出统一写入缓冲区（`std::ostringstream`），包括：

- 模型统计
- 每次重试与缩放信息
- 预处理检查
- 面级网格生成结果
- 全局合并与相交检查
- 失败诊断信息

### 6.2 失败语义

以下情况会抛出 `SurfaceMeshApiException`（非 `return false`）：

- 无可用 surface
- 预处理在所有重试中失败
- 面网格在所有重试中失败
- 总体相交检查在所有重试中失败
- 其他兜底失败

### 6.3 out_log 语义

- `out_log != nullptr` 时：
  - 成功返回前写入完整日志
  - 失败抛异常前写入失败日志

## 7. Catch2 推荐用法

### 7.1 失败即终止（REQUIRE）

```cpp
TiGER::SurfaceMesh mesh;
std::string api_log;

REQUIRE_NOTHROW(
    surface_mesh_api_test_utils::generate_surface_mesh_api(
        model_path, nullptr, params, mesh, output_dir, &api_log));

REQUIRE(!mesh.tris.empty());
```

### 7.2 失败继续执行（CHECK + catch）

```cpp
TiGER::SurfaceMesh mesh;
std::string api_log;
bool ok = false;

try {
    ok = surface_mesh_api_test_utils::generate_surface_mesh_api(
        model_path, nullptr, params, mesh, output_dir, &api_log);
} catch (const surface_mesh_api_test_utils::SurfaceMeshApiException& e) {
    api_log = e.log_buffer();
    INFO(e.what());
    CHECK(false);
}

CHECK(ok);
```

## 8. 输出文件约定

默认输出目录 `../output` 下可能产生：

- `output_surface_mesh.vtk`：最终合并成功网格
- `output_surface_face_<i>_attempt_<k>.vtk`：失败重试时的面级诊断网格
- `failed_face_<i>_attempt_<k>.step`：失败面几何导出（诊断）

## 9. 兼容性与注意事项

- `out_log` 必须是 `std::string*`（可写），不能是 `const std::string*`。
- 若仅需读异常内容，可直接读取 `e.what()` 或 `e.log_buffer()`。
- 本接口为测试工具封装，线程并发时建议每线程使用独立 runner 实例。
