#pragma optimize("", off)
#define CATCH_CONFIG_RUNNER

#include "ship_utils.hpp"
#include "tiger.h"

/**
 * @brief 船舶网格生成完整流程测试用例
 * 
 * 该测试用例按照《船舶案例教程》的步骤，完整演示了从 CAD 几何模型到 CGNS 体网格文件的全流程。
 */
TEST_CASE("test_turbo", "[test0]")
{
    // ========================================================================
    // 变量声明
    // ========================================================================
    Args_ship shipArgs;                    // 船舶网格生成参数（从YAML配置文件加载）
    std::string geoDirPath;                // 几何文件所在目录路径
    std::vector<int> bcList;               // 边界条件ID列表
    TiGER::Geometry shipGeometry;          // 船体CAD几何模型
    TiGER::SurfaceMesh shipSurfaceMesh;    // 主表面网格
    TiGER::SurfaceMesh shipSTLMesh;        // STL背景网格（用于边界条件标记）
    TiGER::SurfaceMesh shipSurfaceMeshUp;  // 水平面以上的表面网格
    TiGER::SurfaceMesh shipSurfaceMeshDown;// 水平面以下的表面网格
    TiGER::VolumeMesh shipVolumeMesh;      // 最终的体网格
    bool useAFT = true;                    // 是否使用AFT算法（推荐true以获得高质量网格）

    // ========================================================================
    // 【教程 第3章 3.1节】几何模型读取及参数配置
    // ========================================================================
    // 功能：
    //   1. 加载 YAML 配置文件（ship_config.yaml）
    //   2. 读取 STEP 格式的船体几何文件（kcs.step）
    //   3. 初始化尺寸场参数（全局尺寸、加密源等）
    readGeometryFromFile(args_filepath, shipArgs, shipGeometry, geoDirPath);

    // ========================================================================
    // 【教程 第3章 3.2节】非结构化表面网格生成
    // ========================================================================
    // 功能：
    //   1. 添加计算域包围盒
    //   2. 生成 STL 离散背景网格
    //   3. 使用 AFT 算法生成高质量船体表面网格
    //   4. 处理对称面（半模情况）
    //   5. 添加自由液面（水平面）
    //   6. 提取特征边
    // 输出：shipSurfaceMesh - 包含船体、对称面、水平面的完整表面网格
    generateUnstructSurfaceMesh(shipGeometry, shipArgs, useAFT, shipSurfaceMesh, geoDirPath, shipSTLMesh, bcList);

    // ========================================================================
    // 【教程 第3章 3.3节】表面网格重构与优化
    // ========================================================================
    // 功能：
    //   1. 根据尺寸场对表面网格进行重新三角化
    //   2. 在船首、船尾、螺旋桨等关键区域进行网格加密
    //   3. 保留特征边（如水线、对称面交线）
    //   4. 优化网格质量（消除狭长三角形、改善单元形状）
    reMesh(shipSurfaceMesh, shipArgs);

    // ========================================================================
    // 【教程 第3章 3.4节】计算域分割
    // ========================================================================
    // 功能：
    //   1. 将表面网格沿水平面（Z = waterface）分割为上下两部分
    //   2. 上部分：水面以上的气相区域
    //   3. 下部分：水面以下的液相区域（包含船体）
    //   4. 为后续分别生成边界层网格做准备
    generateBoundaryMesh(shipSurfaceMesh, geoDirPath, shipSurfaceMeshUp, shipSurfaceMeshDown);

    // ========================================================================
    // 【教程 第3章 3.5节】体网格生成
    // ========================================================================
    // 功能：
    //   1. 在船体表面生成边界层网格（Boundary Layer）
    //      - 紧贴壁面的多层棱柱网格，用于捕捉粘性流体效应
    //      - 层数、厚度由配置文件中的 blConfig 控制
    //   2. 在远场生成远场边界网格
    //   3. 使用 Delaunay 三角化填充内部体网格（四面体）
    //   4. 合并上下两部分体网格
    // 输出：shipVolumeMesh - 完整的混合体网格（棱柱+四面体）
    generateTetMesh(shipArgs, geoDirPath, shipSurfaceMeshUp, shipSurfaceMeshDown, shipVolumeMesh);

    // ========================================================================
    // 【教程 第3章 3.6节】网格文件输出
    // ========================================================================
    // 功能：
    //   1. 从体网格中提取表面边界
    //   2. 将边界条件（Wall, Inlet, Outlet, Symmetry 等）标记到网格上
    //   3. 写入 CGNS 格式文件（vmesh_final.cgns）
    //   4. CGNS 文件可导入到 CFD 求解器（如 Fluent, CFX, Star-CCM+）
    writeVolumeMeshToCGNS(shipVolumeMesh, shipSTLMesh, geoDirPath, bcList, shipArgs);
}

/**
 * @brief 主函数 - 解析命令行参数并运行测试用例
 * 
 * 使用方法：
 *   1. 默认运行（使用默认配置）：
 *      ship.exe
 * 
 *   2. 指定配置文件：
 *      ship.exe -c path/to/config.yaml
 *      或
 *      ship.exe --config path/to/config.yaml
 * 
 *   3. 不带标记直接传入配置文件路径：
 *      ship.exe path/to/config.yaml
 */
int main(int argc, char *argv[])
{
    // ========================================================================
    // 初始化 Catch2 测试框架
    // ========================================================================
    Catch::Session session;

    // ========================================================================
    // 添加自定义命令行选项：--config / -c
    // ========================================================================
    // 允许用户通过命令行指定配置文件路径
    auto cli = session.cli() | Catch::clara::Opt(args_filepath, "config")["--config"]["-c"](
                                   "Path to config file, now can *.txt file. (default file: ship/ship.yaml)");
    session.cli(cli);

    // ========================================================================
    // 解析命令行参数
    // ========================================================================
    int returnCode = session.applyCommandLine(argc, argv);
    if (returnCode != 0) {
        // 解析失败（如非法选项），打印错误信息并退出
        std::cerr << "Please check your files..." << std::endl;
        return returnCode;
    }

    // ========================================================================
    // 处理不带标记的参数（兼容性处理）
    // ========================================================================
    // 如果用户直接输入 "ship.exe config.yaml"（没有 -c），也能识别
    int unmarkedArgCount = 0;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg != "--config" && arg != "-c") {
            if (unmarkedArgCount == 0) {
                args_filepath = arg;  // 第一个不带标记的参数视为配置文件路径
            } else {
                // 多个不带标记的参数是错误的
                std::cerr << "Error: Too many unmarked arguments provided!" << std::endl;
                return 1;
            }
            unmarkedArgCount++;
        }
    }
    
    // ========================================================================
    // 设置默认配置文件路径
    // ========================================================================
    // 如果命令行没有提供配置文件，使用默认路径
    // 从 build/Release 目录运行时，需要向上两级到达 examples 目录
    if (args_filepath.empty()) {
        args_filepath = "../../models/ship/ship_config.yaml";
    }
    std::cout << "1111" << std::endl;

    // ========================================================================
    // 运行所有测试用例
    // ========================================================================
    // Catch2 会自动发现并执行所有 TEST_CASE
    return session.run();
}

#pragma optimize("", on)
