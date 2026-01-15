#define CATCH_CONFIG_RUNNER 
#include "catch.hpp"
#include "turbo_utils.hpp"
#include "test_load_vtk.hpp"

#include <iostream>
#include <memory>

using namespace turbo;

static std::string gCfgPath;

void run(const std::string& path) {
    // ========================================================================
    // 步骤 0: 初始化核心数据结构
    // ========================================================================
    
    // Args: 用户输入参数（网格尺寸、边界条件、叶片数等）
    Args args;
    
    // MeshParam: 算法控制参数（表面网格、边界层、四面体等各模块的技术参数）
    std::unique_ptr<MeshParam> globalParam = std::make_unique<MeshParam>();
    
    // MeshProp: 网格数据容器（几何模型、表面网格、体网格、尺寸场等所有网格数据）
    std::unique_ptr<MeshProp> globalMesh = std::make_unique<MeshProp>();
    
    // InterMediate: 中间计算结果（周期性变换矩阵、拓扑映射关系、输出路径等）
    std::unique_ptr<InterMediate> globalMediate = std::make_unique<InterMediate>();

    // ========================================================================
    // 步骤 1: 加载 YAML 配置文件
    // ========================================================================
    // 作用：
    //   - 读取用户定义的网格参数（网格尺寸、边界层设置、边界条件等）
    //   - 根据 type 字段自动识别为 TurboArgs/AeroArgs/ShipArgs
    //   - 返回多态基类指针 InputArgs，实际指向对应的派生类对象
    auto config = LoadFromYAML(path);

    // ========================================================================
    // 步骤 2: 设置文件路径信息
    // ========================================================================
    // 作用：
    //   - 解析配置文件路径，提取目录路径（用于查找几何文件和保存输出）
    //   - 从配置中获取几何文件名（如 rotor67_L.stp）
    //   - 提取几何文件的基础名称（去掉扩展名）
    //   - 设置输出 CGNS 网格文件的完整路径
    args.fileDirectory = getFilePath(path);             // 例如: "D:/Projects/.../rotor67_L/"
    args.geometryPath = config->path;                   // 例如: "rotor67_L.stp"
    args.geometryBaseName = getFileBaseName(args.geometryPath);  // 例如: "rotor67_L"
    globalMediate->outputPath = args.fileDirectory + '/' + args.geometryBaseName + ".cgns";

    // ========================================================================
    // 步骤 3: 加载 CAD 几何模型
    // ========================================================================
    // 作用：
    //   - 读取 STEP/IGES 格式的 CAD 文件
    //   - 解析几何拓扑（面、边、顶点的连接关系）
    //   - 构建 TiGER::Geometry 对象，包含：
    //     * curves_: 参数化曲线（用于边界网格生成）
    //     * surfaces_: 参数化曲面（用于表面网格生成）
    //     * topo_surf_to_curves_: 面到边的拓扑关系
    //   - 初始化 CAD 内核的函数回调（d0Function, d1Function 等）
    REQUIRE(loadGeometry(args, *globalParam, *globalMesh) == 0);

    // ========================================================================
    // 步骤 4: 设置网格参数
    // ========================================================================
    // 作用：
    //   - 将 YAML 配置中的参数映射到各个算法模块的参数结构
    //   - 设置全局网格尺寸控制（hmin, hmax, 曲率自适应等）
    //   - 配置边界层参数（层数、首层厚度、增长率）
    //   - 解析边界条件分配（对称面、周期面、壁面等）
    //   - 设置尺寸源（点源、线源、面尺寸等局部加密区域）
    REQUIRE(setParameter(config, *globalMesh, *globalParam, *globalMediate, args) == 0);

    // ========================================================================
    // 步骤 5: 构建周期性边界关系
    // ========================================================================
    // 作用：
    //   - 针对涡轮机械的周期性几何特征（如叶片重复排列）
    //   - 识别周期性曲线对（source curve ↔ target curve）
    //   - 识别周期性曲面对（source surface ↔ target surface）
    //   - 计算周期性变换矩阵：
    //     * rotation: 3×3 旋转矩阵（绕轴旋转 360°/bladeNumber）
    //     * translation: 3D 平移向量（轴向平移距离）
    //   - 存储映射关系到 InterMediate::periodicCurve 和 periodicSurface
    //   - 这些关系用于后续生成匹配的周期性网格
    REQUIRE(buildPeriodicRelation(args, *globalMesh, *globalMediate) == 0);

    // ========================================================================
    // 步骤 6: 设置尺寸场管理器
    // ========================================================================
    // 作用：
    //   - 创建背景网格（粗网格的 STL 镶嵌）用于快速尺寸查询
    //   - 初始化各种尺寸源：
    //     * 点源：在指定点附近加密（如叶片前缘）
    //     * 线源：沿线加密（如叶片根部到叶尖）
    //     * 面源：在某些曲面上指定固定尺寸
    //   - 构建 SizingManager，管理所有尺寸控制策略
    //   - 定义尺寸场函数 sizeField(x,y,z)，返回空间中任意点的目标网格尺寸
    //   - 该尺寸场用于所有后续网格生成步骤，实现自适应加密
    REQUIRE(setSizingManager(args, *globalParam, *globalMesh) == 0);

    // ========================================================================
    // 步骤 7: 生成周期性表面网格
    // ========================================================================
    // 作用：
    //   - 对每条 CAD 曲线进行离散化，生成线网格（1D 网格）
    //     * 使用 Grid1D 算法，根据尺寸场自适应采样
    //     * 确保周期性曲线对的网格节点完全匹配
    //   - 对每个 CAD 曲面生成三角形网格（2D 网格）
    //     * 使用 AFT (Advancing Front Technique) 算法
    //     * 输入：曲面边界的线网格 + 尺寸场函数
    //     * 输出：高质量各向同性三角形网格
    //   - 对周期性曲面对：
    //     * 只生成 source 面的网格
    //     * 通过旋转/平移变换生成 target 面的网格
    //     * 确保周期边界的节点完全对应
    //   - 合并所有局部网格为全局表面网格（globalSurfaceMesh）
    //   - 设置边界条件标记（bc 数组）和周期性变换矩阵（per_face 数组）
    REQUIRE(generatePeriodicSurfaceMesh(args, *globalMesh, *globalMediate) == 0);

    // ========================================================================
    // 步骤 8: 生成边界层网格（棱柱层）
    // ========================================================================
    // 作用：
    //   - 在叶片、轮毂、机匣等壁面生成边界层网格
    //   - 使用 ALM (Advancing Layers Method) 算法：
    //     * 从壁面法向挤出多层棱柱单元（Prism/Wedge）
    //     * 首层厚度 = firstLayerLength（控制 y+ 值）
    //     * 每层厚度按 growthRatio 递增
    //     * 总层数 = boundaryLayerNumber
    //   - 处理周期性边界：
    //     * 确保周期面两侧的边界层网格匹配
    //     * 使用 per_face 中的旋转矩阵对齐节点
    //   - 输出：
    //     * boundaryVolumeMesh: 边界层体网格（棱柱单元）
    //     * boundarySurfaceMesh: 边界层底部表面
    //     * boundaryTopSurfaceMesh: 边界层顶部表面（用于填充四面体）
    //   - 边界层网格用于捕捉近壁面的高梯度流动（湍流边界层）
    REQUIRE(generateBoundaryLayer(args, *globalMediate, *globalMesh, *globalParam) == 0);

    // ========================================================================
    // 步骤 9: 对称面网格优化（可选）
    // ========================================================================
    // 作用：
    //   - 针对对称边界（如转静交界面）的网格质量优化
    //   - 处理边界层网格与对称面的交界：
    //     * 识别边界层顶部与对称面的交线
    //     * 重新生成交界处的表面网格，消除不匹配
    //   - 修复可能出现的网格缺陷：
    //     * 删除短边（小于阈值的边）
    //     * 合并过近的节点
    //     * 改善单元形状质量
    //   - 生成对称面上缺失的网格片段（symmetryMissingMesh）
    //   - 确保后续四面体填充时网格拓扑封闭
    REQUIRE(symmetryOptimize(args, *globalMesh, *globalMediate) == 0);

    // ========================================================================
    // 步骤 10: 生成四面体体网格并合并
    // ========================================================================
    // 作用：
    //   - 准备四面体网格生成的输入表面：
    //     * 边界层顶部表面（boundaryTopSurfaceMesh）
    //     * 对称面补充网格（symmetryMissingMesh）
    //     * 合并为封闭的表面网格（globalTetSurface）
    //   - 使用 Delaunay 三角化算法填充内部体积：
    //     * TetGrid_DT 算法生成约束 Delaunay 四面体网格
    //     * 输入：封闭表面 + 尺寸场函数
    //     * 输出：tetVolumeMesh（四面体单元）
    //   - 合并两种体网格：
    //     * 棱柱单元（近壁面边界层）
    //     * 四面体单元（远场填充）
    //     * 生成 globalVolumeMesh（混合网格）
    //   - 提取最终表面网格并标记边界条件：
    //     * extractSurfaceMesh: 从体网格提取表面
    //     * markSurfaceMesh: 将边界条件标记到表面单元
    REQUIRE(generateVolumeMesh(args, *globalMesh, *globalMediate, *globalParam) == 0);

    // ========================================================================
    // 步骤 11: 输出网格文件
    // ========================================================================
    // 作用：
    //   - 将最终的体网格写入 CGNS 格式文件（*.cgns）
    //   - CGNS 文件包含：
    //     * 节点坐标数组
    //     * 单元连接表（四面体、棱柱、金字塔等）
    //     * 边界条件标记（Wall, Inlet, Outlet, Symmetry, Periodic 等）
    //     * 周期性边界的变换矩阵
    //   - 可选：输出 VTK 格式用于可视化（ParaView）
    //   - 输出的网格文件可直接导入 CFD 求解器：
    //     * Fluent, CFX, Star-CCM+, OpenFOAM 等
    //     * 用于涡轮机械的流场数值模拟
    REQUIRE(outputMesh(args, *globalMediate, *globalMesh) == 0);
}

TEST_CASE("turbo", "[turbo]") {
    run(gCfgPath);
}

int main(int argc, char* argv[]) {
    Catch::Session session;

    using namespace Catch::clara;

    // TODO: 624
    // std::string cfgPath = "C:/Users/28658/Desktop/done/input/examples/models/turbo/gee3/gee3_new.yaml";

    // std::string cfgPath = "../examples/models/turbo/rotor67_L/rotor67_L.yaml";
    std::string cfgPath = "D:\\Projects\\tmp\\integration\\examples\\models\\turbo\\rotor67_L\\rotor67_L.yaml";

    auto cli = session.cli()
        | Opt(cfgPath, "config.yaml")["-c"]["--config"]("YAML config file");

    session.cli(cli);

    if (int ret = session.applyCommandLine(argc, argv)) {
        return ret;
    }

    std::cout << "config file: " << (cfgPath) << "\n";

    auto file_exists = [](const std::string& path) {
        if (FILE* file = std::fopen(path.c_str(), "r")) {
            std::fclose(file);
            return true;
        }
        return false;
        };

    auto check_extension = [](const std::string& path,
        const std::vector<std::string>& exts) {
            const size_t dot_pos = path.rfind('.');
            if (dot_pos == std::string::npos) return false;

            std::string ext = path.substr(dot_pos);
            std::transform(ext.begin(), ext.end(), ext.begin(),
                [](unsigned char c) { return std::tolower(c); });

            for (const auto& e : exts) {
                if (ext == e) return true;
            }
            return false;
        };

    bool is_valid = true;

    if (!file_exists((cfgPath))) {
        std::cerr << "config file is not exist: " << (cfgPath) << "\n";
        is_valid = false;
    }

    if (!check_extension((cfgPath), { ".yaml", ".yml" })) {
        std::cerr << "file type is error: " << (cfgPath)
            << " - must be *.yaml or *.yml file\n";
        is_valid = false;
    }

    if (!is_valid) {
        std::cerr << "\nplease use valid *.yaml file:\n"
            << "  " << argv[0] << " -c config.yaml\n"
            << "or use default file(if default.yaml exist)\n";
        return EXIT_FAILURE;
    }

    std::cout << "The configuration verification is passed: " << (cfgPath) << "\n\n";

    gCfgPath = (cfgPath);

    return session.run();
}

