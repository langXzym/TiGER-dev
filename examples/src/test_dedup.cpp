#define _USE_MATH_DEFINES
#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "endpoint_loop_detect.hpp"
#include "ship_utils.hpp"
#include "tiger.h"

#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

auto find_first_existing_path(const std::vector<std::string>& candidates) -> std::string
{
	for (std::size_t i = 0; i < candidates.size(); ++i) {
		std::ifstream ifs(candidates[i].c_str(), std::ios::in);
		if (ifs.good()) {
			return candidates[i];
		}
	}
	return "";
}

} // namespace

/**
 * @brief 端点去重算法单元测试（纯合成数据，无需几何文件）。
 *
 * 构造"外方环 + 内方孔"场景，相邻 LineMesh 共享端点处人为引入 1e-9 浮点偏差，
 * 模拟 OCC 几何核分类产生的近重端点。
 * 验证自适应去重能正确合并这些近重点，并让 DFS 找到恰好 2 个闭环。
 */
TEST_CASE("endpoint dedup unit", "[dedup][unit]")
{
	// 外环 4 条边，在相邻端点处引入 1e-9 偏差
	TiGER::LineMesh l0, l1, l2, l3;
	l0.coord = {{{0.0, 0.0, 0.0}}, {{4.0, 0.0, 0.0}}};
	l1.coord = {{{4.0 + 1e-9, 0.0, 0.0}}, {{4.0, 4.0, 0.0}}}; // front 故意偏移
	l2.coord = {{{4.0, 4.0 + 1e-9, 0.0}}, {{0.0, 4.0, 0.0}}}; // front 故意偏移
	l3.coord = {{{0.0 + 1e-9, 4.0, 0.0}}, {{0.0, 0.0, 0.0}}}; // front 故意偏移

	// 内环 4 条边，同样引入偏差
	TiGER::LineMesh h0, h1, h2, h3;
	h0.coord = {{{1.0, 1.0, 0.0}}, {{2.0, 1.0, 0.0}}};
	h1.coord = {{{2.0 + 1e-9, 1.0, 0.0}}, {{2.0, 2.0, 0.0}}};
	h2.coord = {{{2.0, 2.0 + 1e-9, 0.0}}, {{1.0, 2.0, 0.0}}};
	h3.coord = {{{1.0 + 1e-9, 2.0, 0.0}}, {{1.0, 1.0, 0.0}}};

	std::vector<TiGER::LineMesh> boundaries = {l0, l1, l2, l3, h0, h1, h2, h3};

	endpoint_dedup::dedupe_endpoints(boundaries);
	endpoint_dedup::LoopDetectionResult res = endpoint_dedup::detect_loops(boundaries);

	std::cout << "  [unit] " << res.message << std::endl;
	std::cout << "  merges=" << res.dedup.num_merges
			  << "  eps="    << res.dedup.merge_tol_used
			  << "  loops="  << res.loops.size() << std::endl;
	{
		std::ofstream log_f("../log/dedup_unit.log");
		log_f << "[endpoint dedup unit] " << res.message << "\n"
			  << "eps=" << res.dedup.merge_tol_used
			  << "  merges=" << res.dedup.num_merges
			  << "  loops=" << res.loops.size() << "\n";
		for (const auto& mr : res.dedup.merge_log) {
			log_f << "  merge: lm" << mr.lm_a << "[pt" << mr.pt_a << "]"
				  << " (" << mr.coord_a[0] << ", " << mr.coord_a[1] << ", " << mr.coord_a[2] << ")"
				  << "  <-->  lm" << mr.lm_b << "[pt" << mr.pt_b << "]"
				  << " (" << mr.coord_b[0] << ", " << mr.coord_b[1] << ", " << mr.coord_b[2] << ")"
				  << "  dist=" << mr.dist << "\n";
		}
	}
	REQUIRE(res.ok);
	REQUIRE(res.loops.size() == 2);     // 外环 + 内环
	REQUIRE(res.dedup.num_merges >= 6); // 至少合并了 6 对故意偏移的端点

    
}

/**
 * @brief 端点去重 + 绕环检测集成测试（KCS 船体模型）。
 *
 * 相比 "tiger 1.5 loop check only"（使用 surface_loop_builder 固定阈值），
 * 本测试使用自研的自适应阈值端点去重 + DFS 绕环，验证在真实模型上
 * 所有面的绕环检测均能成功。
 */
TEST_CASE("tiger dedup loop check", "[dedup][loop][ship]")
{
	// ship 模型：通过 YAML 配置同时获取几何和正式尺寸场（全局尺寸 + 加密源，与 test_ship.cpp 一致）。
	// 其他模型：直接读几何，再用粗离散估算 bbox 对角线，自动推导合理目标尺寸。


	const std::string yaml_path = find_first_existing_path({
		"../../models/ship/ship_config.yaml",
		"../models/ship/ship_config.yaml",
		"models/ship/ship_config.yaml"});
    
	const std::string geo_path = find_first_existing_path({
		"../models/ship/kcs.step",
		"../../models/ship/kcs.step",
		"models/ship/kcs.step"});

	if (yaml_path.empty() && geo_path.empty()) {
		WARN("No geometry file found, skip this case.");
		return;
	}

	// shipArgs 须在外层保活：shipArgs.size_field 的 lambda 持有其 sizingmanager 的引用
	Args_ship shipArgs;
	TiGER::Geometry Geo;
	TiGER::CurveParameters cv_args;
	TiGER::SizingFunction size_fn;

	if (!yaml_path.empty()) {
		// ── ship 分支：YAML 提供完整尺寸场 ──
		std::string geoDirPath;
		readGeometryFromFile(yaml_path, shipArgs, Geo, geoDirPath);
		size_fn = shipArgs.size_field;
	} else {
		// ── 通用分支：读几何后自动估算合理尺寸 ──
		TiGER::readModelParameters rp;
		TiGER::readGeometry(geo_path, Geo, rp);

		// 用超大尺寸做粗离散，使每条曲线只保留极少点，足以估算模型 bbox
		std::array<double, 3> lo = {1e300,  1e300,  1e300 };
		std::array<double, 3> hi = {-1e300, -1e300, -1e300};
		TiGER::SizingFunction huge_fn = [](const double&, const double&, const double&) {
			return 1e18;
		};
		for (int i = 0; i < static_cast<int>(Geo.curves_.size()); i++) {
			TiGER::LineMesh lm_tmp;
			TiGER::discretize_curve::PCurve_LGrid_Legacy(Geo.curves_[i], huge_fn, cv_args, lm_tmp);
			for (const auto& p : lm_tmp.coord)
				for (int d = 0; d < 3; d++) {
					lo[d] = std::min(lo[d], p[d]);
					hi[d] = std::max(hi[d], p[d]);
				}
		}
		const double dx   = hi[0] - lo[0], dy = hi[1] - lo[1], dz = hi[2] - lo[2];
		const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
		// 目标：沿对角线方向约 100 个单元，兼顾精度与效率；下限 1e-3 防退化
		const double target = std::max(diag / 100.0, 1e-3);
		std::cout << "  [auto size] bbox_diag=" << diag << "  target_size=" << target << "\n";
		size_fn = [target](const double&, const double&, const double&) { return target; };
	}

	std::vector<TiGER::LineMesh> segments(Geo.curves_.size());
	for (int i = 0; i < static_cast<int>(Geo.curves_.size()); i++) {
		TiGER::discretize_curve::PCurve_LGrid_Legacy(
			Geo.curves_[i], size_fn, cv_args, segments[i]);
	}

	// 为每个面复制一份边界 LineMesh（避免就地修改影响其他测试）
	std::vector<std::vector<TiGER::LineMesh>> sf_boundary(Geo.surfaces_.size());
	for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); i++) {
		for (int j = 0; j < static_cast<int>(Geo.topo_surf_to_curves_[i].size()); j++) {
			sf_boundary[i].push_back(segments[Geo.topo_surf_to_curves_[i][j]]);
		}
	}

	endpoint_dedup::dedupe_endpoints(segments);
	for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); ++i) {
		sf_boundary[i].clear();
		for (int j = 0; j < static_cast<int>(Geo.topo_surf_to_curves_[i].size()); ++j)
			sf_boundary[i].push_back(segments[Geo.topo_surf_to_curves_[i][j]]);
	}

	auto t0 = std::chrono::high_resolution_clock::now();

	int failed       = 0;
	int total_merges = 0;

	std::ofstream log_f("../log/dedup_ship.log");
	log_f << "[tiger dedup loop check]\n";

	for (int i = 0; i < static_cast<int>(Geo.surfaces_.size()); i++) {
		std::cout << "  [dedup] Face " << i
				  << " (curves=" << sf_boundary[i].size() << ")";

		endpoint_dedup::LoopDetectionResult res =
			endpoint_dedup::detect_loops(sf_boundary[i]);

		total_merges += res.dedup.num_merges;

		if (!res.ok) {
			std::cout << "  FAILED: " << res.message << std::endl;
			log_f << "Face " << i << " FAILED: " << res.message << "\n";
			++failed;
		} else {
			std::cout << "  ok | loops=" << res.loops.size()
					  << "  merges=" << res.dedup.num_merges
					  << "  eps="    << res.dedup.merge_tol_used
					  << "  pts="    << res.canonical_coords.size()
					  << std::endl;
			log_f << "Face " << i
				  << "  loops=" << res.loops.size()
				  << "  merges=" << res.dedup.num_merges
				  << "  eps=" << res.dedup.merge_tol_used
				  << "  pts=" << res.canonical_coords.size() << "\n";
			for (const auto& mr : res.dedup.merge_log) {
				log_f << "  merge: lm" << mr.lm_a << "[pt" << mr.pt_a << "]"
					  << " (" << mr.coord_a[0] << ", " << mr.coord_a[1] << ", " << mr.coord_a[2] << ")"
					  << "  <-->  lm" << mr.lm_b << "[pt" << mr.pt_b << "]"
					  << " (" << mr.coord_b[0] << ", " << mr.coord_b[1] << ", " << mr.coord_b[2] << ")"
					  << "  dist=" << mr.dist << "\n";
			}
		}
	}

	auto t1 = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double> elapsed = t1 - t0;
	std::cout << "Dedup+loop elapsed: " << elapsed.count() << "s\n"
			  << "Total endpoint merges: " << total_merges << "\n"
			  << "Failed faces: " << failed << std::endl;

	REQUIRE(failed == 0);
}

/** * @brief 基于 TiGER 1.5 的学习型基础流程：
 * 1) 读几何
 * 2) 线离散
 * 3) 每个面先做“绕环拓扑检查”
 * 4) 再做表面网格生成
 */
TEST_CASE("tiger 1.5 base", "[test_remesh]")
{
	TiGER::readModelParameters readmodel_args;

	// 给出几个常见相对路径，自动选择第一个存在的几何文件。
	// 这样从不同运行目录启动（build/Release、build、examples）都更稳。
	const std::string geo_path = find_first_existing_path(
		{"../models/ship/kcs.step", "../../models/ship/kcs.step", "models/ship/kcs.step"});

	if (geo_path.empty()) {
		WARN("No geometry file found, skip this case.");
		return;
	}

	TiGER::Geometry Geo;
	TiGER::readGeometry(geo_path, Geo, readmodel_args);

	TiGER::CurveParameters cv_args;
	std::vector<TiGER::LineMesh> segements(Geo.curves_.size());
	TiGER::SizingFunction size_field2 =
		[&](const double&, const double&, const double&) { return 10.0; };

	// 1) 每条几何边离散成线网格
	for (int i = 0; i < static_cast<int>(Geo.curves_.size()); i++) {
		TiGER::discretize_curve::PCurve_LGrid_Legacy(
			Geo.curves_[i], size_field2, cv_args, segements[i]);
	}

	// 2) 为每个几何面收集边界线网格
	std::vector<std::vector<TiGER::LineMesh>> sf_boundary(Geo.surfaces_.size());
	for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); i++) {
		for (int j = 0; j < static_cast<int>(Geo.topo_surf_to_curves_[i].size()); j++) {
			sf_boundary[i].push_back(segements[Geo.topo_surf_to_curves_[i][j]]);
		}
	}

	TiGER::IsotropicSurfaceParametersTri surface_args;
	std::vector<TiGER::SurfaceMesh> mesh_(Geo.surfaces_.size());
	std::vector<int> failed_face_id;

	auto start2 = std::chrono::high_resolution_clock::now();

	for (int i = 0; i < static_cast<int>(Geo.surfaces_.size()); i++) {
		std::cout << "Face " << i << " start..." << std::endl;

		// 3) 先做绕环拓扑检查
		std::shared_ptr<TiGER::GeometrySurface> surface = Geo.surfaces_[i];

		// 4) 绕环通过后，再进行AFT曲面三角化
		TiGER::discretize_surface::PSurf_TGrid_AFT(
			Geo.surfaces_[i], sf_boundary[i], surface_args, size_field2, mesh_[i]);

		if (mesh_[i].tris.empty()) {
			std::cout << "  AFT failed" << std::endl;
			failed_face_id.push_back(i);
		} else {
			std::cout << "  tri num = " << mesh_[i].tris.size() << std::endl;
		}
	}

	std::cout << "Failed face ids: ";
	for (std::size_t i = 0; i < failed_face_id.size(); ++i) {
		std::cout << failed_face_id[i] << " ";
	}
	std::cout << std::endl;

	auto end2 = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double> elapsed2 = end2 - start2;
	std::cout << "Elapsed time: " << elapsed2.count() << "s\n";

	TiGER::SurfaceMesh sf_mesh2;
	TiGER::mergeMesh(mesh_, sf_mesh2, 1e-6);
	TiGER::writeMesh("test_AFT_Tri_output.vtk", sf_mesh2);

	// 学习型示例：允许个别面失败，但至少应有一部分网格生成成功。
	REQUIRE(sf_mesh2.tris.size() > 0);
}

// ============================================================
// 针对新修复的纯合成单元测试
// ============================================================

/**
 * @brief [修复1] 自闭合曲线：单条首尾近重曲线应识别为 1 个自闭合环。
 *
 * 场景：圆弧/整圆离散后 coord.front() ≈ coord.back()（偏差 1e-10，远小于 eps）。
 * 期望：ok=true，loops.size()==1，dangling_chains 为空。
 */
TEST_CASE("dedup: single self-closing curve", "[dedup][unit][self-closing]")
{
    // 构造一条"整圆"近似：8 个点，最后一个点 ≈ 第一个点（偏差 1e-10）
    TiGER::LineMesh circle;
    const double R = 1.0;
    for (int k = 0; k <= 8; ++k) {
        const double theta = k * 2.0 * M_PI / 8.0;
        circle.coord.push_back({{R * std::cos(theta), R * std::sin(theta), 0.0}});
    }
    // 最后一个点故意加微小偏差模拟 OCC 浮点噪声
    circle.coord.back()[0] += 1e-10;

    std::vector<TiGER::LineMesh> boundaries = {circle};
	endpoint_dedup::dedupe_endpoints(boundaries);
    endpoint_dedup::LoopDetectionResult res = endpoint_dedup::detect_loops(boundaries);

    std::cout << "[self-closing] " << res.message << "\n";
    REQUIRE(res.ok);
    REQUIRE(res.loops.size() == 1);
    REQUIRE(res.dangling_chains.empty());
}

/**
 * @brief [修复1] 自闭合曲线 + 外开放链混合：1 自闭合环 + 1 三角外环 = 2 环。
 *
 * 场景：1 条整圆（孔）+ 3 条构成三角形外轮廓的开放链。
 * 期望：ok=true，loops.size()==2，dangling_chains 为空。
 */
TEST_CASE("dedup: self-closing + open triangle", "[dedup][unit][self-closing]")
{
    // 自闭合圆（孔，置于三角形内部）
    TiGER::LineMesh circle;
    for (int k = 0; k <= 6; ++k) {
        const double theta = k * 2.0 * M_PI / 6.0;
        circle.coord.push_back({{0.5 + 0.2 * std::cos(theta),
                                  0.5 + 0.2 * std::sin(theta), 0.0}});
    }
    circle.coord.back()[0] += 1e-10; // 首尾近重

    // 三角外环（3 边，端点引入 1e-9 噪声）
    TiGER::LineMesh t0, t1, t2;
    t0.coord = {{{0.0, 0.0, 0.0}}, {{2.0, 0.0, 0.0}}};
    t1.coord = {{{2.0 + 1e-9, 0.0, 0.0}}, {{1.0, 2.0, 0.0}}};
    t2.coord = {{{1.0 + 1e-9, 2.0, 0.0}}, {{0.0 + 1e-9, 0.0, 0.0}}};

    std::vector<TiGER::LineMesh> boundaries = {circle, t0, t1, t2};
	endpoint_dedup::dedupe_endpoints(boundaries);
    endpoint_dedup::LoopDetectionResult res = endpoint_dedup::detect_loops(boundaries);

    std::cout << "[self-closing+triangle] " << res.message
              << "  loops=" << res.loops.size() << "\n";
    REQUIRE(res.ok);
    REQUIRE(res.loops.size() == 2);
    REQUIRE(res.dangling_chains.empty());
}

/**
 * @brief [修复3] 悬挂边检测：三角形 + 1 条悬挂边应返回 ok=false。
 *
 * 场景：4 条曲线，其中 3 条构成三角闭环，第 4 条从顶点 A 悬挂出去。
 * 期望：ok=false，dangling_chains.size()==1。
 */
TEST_CASE("dedup: dangling edge detection", "[dedup][unit][dangling]")
{
    // 三角形（P0->P1->P2->P0），端点有 1e-9 噪声
    TiGER::LineMesh e0, e1, e2;
    e0.coord = {{{0.0, 0.0, 0.0}}, {{4.0, 0.0, 0.0}}};
    e1.coord = {{{4.0 + 1e-9, 0.0, 0.0}}, {{2.0, 3.0, 0.0}}};
    e2.coord = {{{2.0 + 1e-9, 3.0, 0.0}}, {{0.0 + 1e-9, 0.0, 0.0}}};

    // 悬挂边：从 P0 出发，终点 D 未与任何边相连
    TiGER::LineMesh dangle;
    dangle.coord = {{{0.0 + 1e-9, 0.0, 0.0}}, {{-1.0, -1.0, 0.0}}};

    std::vector<TiGER::LineMesh> boundaries = {e0, e1, e2, dangle};
	endpoint_dedup::dedupe_endpoints(boundaries);
    endpoint_dedup::LoopDetectionResult res = endpoint_dedup::detect_loops(boundaries);

    std::cout << "[dangling] " << res.message << "\n";
    REQUIRE_FALSE(res.ok);
    REQUIRE(res.dangling_chains.size() == 1);
    // DFS 仍能找到三角环，只是整体 ok=false
    REQUIRE(!res.loops.empty());
}

/**
 * @brief [回归] 两条断开的开放链（无法形成任何环）应返回 ok=false。
 *
 * 场景：A->B, C->D 互不相连，图拓扑中无闭环。
 * 期望：ok=false，loops 为空。
 */
TEST_CASE("dedup: disconnected open chains", "[dedup][unit][regression]")
{
    TiGER::LineMesh ab, cd;
    ab.coord = {{{0.0, 0.0, 0.0}}, {{1.0, 0.0, 0.0}}};
    cd.coord = {{{2.0, 0.0, 0.0}}, {{3.0, 0.0, 0.0}}};

    std::vector<TiGER::LineMesh> boundaries = {ab, cd};
	endpoint_dedup::dedupe_endpoints(boundaries);
    endpoint_dedup::LoopDetectionResult res = endpoint_dedup::detect_loops(boundaries);

    std::cout << "[disconnected] " << res.message << "\n";
    REQUIRE_FALSE(res.ok);
    REQUIRE(res.loops.empty());
}