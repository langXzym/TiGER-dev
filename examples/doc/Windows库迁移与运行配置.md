# Windows 库迁移与运行配置

## 1. 迁移来源

本次 Windows 预编译库统一从以下目录迁移：

- `windows_x64_msvc_2022/include`
- `windows_x64_msvc_2022/release/lib`
- `windows_x64_msvc_2022/release/bin`
- `windows_x64_msvc_2022/extern`
- `windows_x64_msvc_2022/tools/include`

## 2. 已同步到工作区的目录

已完成同步的目标目录如下：

- `include`
- `lib`
- `bin`
- `extern/cgns`
- `extern/opencascade`
- `extern/gmp`
- `extern/eigen`
- `extern/libigl`
- `tools/include`

以下开发期目录保留原工作区版本，未被新版目录覆盖：

- `extern/catch2`
- `extern/cli11`
- `extern/geom`

原因：这些目录仍被 examples 下的 CMake 构建脚本直接引用。

## 3. 本次兼容性调整

为了让旧示例适配新版库接口，已做以下代码兼容：

- `PSurf_TGrid_STL` 的第二个参数已从嵌套边界列表改为单层 `std::vector<TiGER::LineMesh>`。
- `BoundaryLayerParameters` 已替换为 `ALMBoundaryLayerParameters`。
- `TiGER::ptgrid_alm::PGrid_ALM` 已替换为 `TiGER::ptgrid::PGrid_ALM`。
- `writeMesh(..., "faceid")` / `writeMesh(..., "hangingface")` 的旧字符串重载已移除，改为新版默认写出接口。
- `tools/include` 已补齐，因为新版 `include/sizing_func` 依赖 `tools/include/internal` 下的新头文件。

涉及的示例适配文件：

- `examples/utils/surface_mesh_utils.hpp`
- `examples/utils/ship_utils.hpp`
- `examples/utils/turbo_utils.hpp`
- `examples/src/test_aerodynamic.cpp`
- `examples/src/test.cpp`

## 4. VS Code 运行配置

已新增 `/.vscode/launch.json`，可直接在 VS Code 中启动以下示例：

- `surface_mesh_api`
- `aerodynamic`
- `ship`
- `base_remesh`
- `base_dedup`
- `turbomachinery`

这些启动项会自动向进程注入以下运行时搜索路径：

- `${workspaceFolder}/bin`
- `${workspaceFolder}/extern/cgns/bin`
- `${workspaceFolder}/extern/opencascade/bin`
- `${workspaceFolder}/extern/gmp/bin`

这样可以避免直接双击或裸命令运行时出现缺失 DLL 的问题。

## 5. CMake 工作区配置

已将 `/.vscode/settings.json` 中的 `cmake.sourceDirectory` 修正为当前仓库路径：

- `D:/integration/examples`

避免继续使用旧机器上的历史路径。

## 6. 验证结果

### 6.1 单项运行验证

- `examples/build/Release/surface_mesh_api.exe` 在补充 PATH 后已运行成功。
- 运行结果：`All tests passed (2 assertions in 1 test case)`。

### 6.2 批量编译验证

已执行：

- `MSBuild examples/build/ALL_BUILD.vcxproj /p:Configuration=Release /p:Platform=x64 /m`

最终结果：

- `0` warning
- `0` error

说明 examples 当前纳入构建的示例工程已经全部通过新版库迁移后的编译验证。

## 7. 后续维护建议

后续如果再次替换 `windows_x64_msvc_2022` 下的库，建议按以下顺序执行：

1. 先同步 `include`、`lib`、`bin`、`extern`、`tools/include`。
2. 再编译 `examples/build/ALL_BUILD.vcxproj`。
3. 若出现接口错误，优先检查：
   - 边界层参数类型是否变更
   - 命名空间是否变更
   - `writeMesh` / `readMesh` 的参数签名是否变更
   - `tools/include/internal` 是否新增依赖
4. 最后通过 VS Code 的 launch 配置验证可执行程序运行时 DLL 是否完整。