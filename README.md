项目名: TiGER 集成示例（mesh generation）
=====================================

简介
----
这是一个基于 TiGER 网格生成库的示例工程（包含空气动力学、船舶、涡轮机械等示例）。
工程演示了从 CAD -> STL -> 表面网格 -> 边界层（棱柱）-> 四面体体网格 -> 混合网格 -> CGNS 输出的完整流程。

目录结构（重要项）
------------------
- `examples/`：示例代码与 CMake/Visual Studio 项目（`test_aerodynamic.cpp`、`test_ship.cpp` 等）。
- `include/`：项目头文件与模块（如 `tetgrid_dt/`、`ptgrid_alm/`、`psurf_tgrid_aft/` 等）。
- `extern/`：第三方依赖的源码/头（例如 `catch2`, `cli11`, `eigen`, `opencascade`, `libigl`, `cgns` 等）。
- `models/`：示例所用配置/几何/配置文件（例如 `models/aerodynamic/f6/configure.txt`）。
- `build/`、`bin/`：构建输出（本地生成时出现）。

主要功能点
------------
- 表面网格生成：AFT（Advancing Front Technique）用于各向同性表面网格。
- 各向异性/边界层：ALM（Advancing Layers Method）生成棱柱边界层。
- 体网格生成：`TetGrid_DT`（约束 Delaunay）生成四面体并与棱柱合并形成混合网格。
- 输出：VTK 用于调试/可视化，最终输出 CGNS 供 CFD 求解器使用。

依赖（构建前请确保已安装或能从 `extern/` 编译）
-------------------------------------------------
- 构建工具：`CMake`（建议 >= 3.15），Visual Studio（Windows）或等价的 MSVC/GCC/Clang 工具链
- 数值/几何库：`Eigen`（线性代数）
- CAD/几何：`OpenCASCADE`（几何读取/处理）
- 网格/可视化：`libIGL`（若存在，部分工具用到）
- 命令行/测试：`CLI11`（可选），`Catch2`（单元/示例测试）
- CGNS：用于写入 CFD 输入文件（`cgns` 库）
- YAML 或其它配置解析（视 `extern/` 中内容而定，例如 `yaml`）

构建（Windows 示例）
---------------------
建议在项目根目录执行：

```powershell
mkdir build
cd build
cmake .. -G "Visual Studio 17 2022" -A x64
cmake --build . --config Release
```

说明：如使用其它平台，请相应替换 `-G` 选项或使用 `ccmake` / `cmake` 命令行生成合适构建文件。

运行示例
---------
- 示例可在 `examples/build/` 或生成的可执行目录中找到（例如 `test_aerodynamic.exe`）。
- 以 `test_aerodynamic` 为例（生成后）：

```powershell
# 以 Release 配置为例
.\examples\build\Release\test_aerodynamic.exe
```

输出文件与位置
----------------
- 中间/调试输出（VTK）：`output_stage1_geometry_stl.vtk`、`output_stage2_background_mesh.vtk`、`output_stage3_*.vtk` 等（位于运行目录）
- 边界层：`output_stage8_prism_volume.vtk`、`output_stage8_prism_bottom_surface.vtk`、`output_stage8_prism_top_surface.vtk`
- 四面体体网格：`output_stage9_tetrahedral_volume.vtk`
- 最终混合体网格：`output_stage10_final_volume_mesh.vtk`
- 最终 CGNS：`<filename>_CGNS.cgns`（生成路径以配置为准，代码中使用 `dirName + "/" + fileName + "_CGNS.cgns"`）

如何在 ParaView 中查看（快速指南）
----------------------------------
- 打开 ParaView，File → Open，加载对应的 `.vtk` 文件（可同时加载棱柱体网格与表面网格进行对比）
- 使用 `Slice` 查看内部截面；`Extract Cells By Type` 可分离四面体/棱柱；`Mesh Quality` 评估单元质量。

配置
----
- 示例的模型/参数由 `models/<case>/configure.txt` 控制（例如 `models/aerodynamic/f6/configure.txt`）。
- `FileName=` 字段指定要读取的几何文件（STP/STEP），其他字段控制 `globalhMax/globalhMin`、边界层参数 `globalStepLength/globalNumOfLayers/globalRatio` 等。

调试与常见问题
-----------------
- 找不到库：确保第三方库路径在系统路径或 CMake 找得到（可在 `CMakeLists.txt` 中调整查找逻辑）。
- 可视化切片看起来全是三角形：这是因为切面与四面体相交得到的多边形通常为三角形或三角形组合；若想看到棱柱的四边形截面，请单独加载 `output_stage8_prism_volume.vtk` 并切片或使用 `Extract Cells By Type`。
- 四面体/棱柱衔接问题：先检查 `output_stage8_prism_top_surface.vtk`（边界层顶面）是否与 `output_stage9_tetrahedral_volume.vtk` 的底面匹配。

贡献
----
- 欢迎提交 PR 或 issues。请保持代码风格一致并在提交前通过本地测试（`Catch2` 测试）。

版权 & 许可
--------------
该仓库中各第三方依赖遵循其各自许可，请在分发或商业使用前核查每个依赖的许可条款。

如需我把 README 翻译为英文，或添加 CI 构建脚本、示例运行脚本（PowerShell / Bash），我可以继续补充。
