#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "surface_loop_builder.hpp"
#include "tiger.h"

#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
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
 * @brief 纯算法单元测试：验证“去重 + 拓扑度校验 + 外内环识别”逻辑。
 */
TEST_CASE("surface loop builder basic", "[loop][unit]")
{
	// 构造一个“外方环 + 内方孔”的输入，且跨 LineMesh 含重复端点
	TiGER::LineMesh l0, l1, l2, l3; // 外环4条边
	l0.coord = {{0, 0, 0}, {4, 0, 0}};
	l1.coord = {{4, 0, 0}, {4, 4, 0}};
	l2.coord = {{4, 4, 0}, {0, 4, 0}};
	l3.coord = {{0, 4, 0}, {0, 0, 0}};

	TiGER::LineMesh h0, h1, h2, h3; // 内环4条边
	h0.coord = {{1, 1, 0}, {2, 1, 0}};
	h1.coord = {{2, 1, 0}, {2, 2, 0}};
	h2.coord = {{2, 2, 0}, {1, 2, 0}};
	h3.coord = {{1, 2, 0}, {1, 1, 0}};

	std::vector<TiGER::LineMesh> input = {l0, l1, l2, l3, h0, h1, h2, h3};

	// 简单投影：z=0平面，直接取 (x,y) 作为UV
	loop_builder::ProjectFunction proj =
		[](const std::array<double, 3>& xyz,
		   const double&,
		   const std::array<double, 2>&,
		   std::array<double, 2>& uv) {
			uv = {xyz[0], xyz[1]};
		};

	const loop_builder::BuildLoopsResult res = loop_builder::build_surface_loops(input, proj);
	REQUIRE(res.ok);
	REQUIRE(res.loops.size() == 2);

	int outer_count = 0;
	double outer_area = 0.0;
	double inner_area = 0.0;
	for (std::size_t i = 0; i < res.loops.size(); ++i) {
		if (res.loops[i].is_outer) {
			++outer_count;
			outer_area = res.loops[i].abs_area;
		} else {
			inner_area += res.loops[i].abs_area;
		}
	}

	REQUIRE(outer_count == 1);
	REQUIRE(outer_area > inner_area);
}

/**
 * @brief 基于 TiGER 1.5 的学习型基础流程：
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
		[&](const double&, const double&, const double&) { return 1.0; };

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
		loop_builder::ProjectFunction proj =
			[surface](const std::array<double, 3>& xyz,
					  const double& eps,
					  const std::array<double, 2>& hint,
					  std::array<double, 2>& uv) {
				surface->projectFunction(xyz, eps, hint, uv);
			};

		const loop_builder::BuildLoopsResult loop_res =
			loop_builder::build_surface_loops(sf_boundary[i], proj);

		if (!loop_res.ok) {
			std::cout << "  loop check failed: " << loop_res.message << std::endl;
			failed_face_id.push_back(i);
			continue;
		}

		int outer_num = 0;
		for (std::size_t lid = 0; lid < loop_res.loops.size(); ++lid) {
			if (loop_res.loops[lid].is_outer) ++outer_num;
		}
		std::cout << "  loops=" << loop_res.loops.size()
				  << ", outer=" << outer_num
				  << ", unique_pts=" << loop_res.unique_xyz.size() << std::endl;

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
