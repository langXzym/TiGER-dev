#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "endpoint_dedup.hpp"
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

/** * @brief 仅验证绕环检查对所有面均成功，不做 AFT 网格生成。
 * 适用于快速回归：只测 loop_builder 逻辑，耗时远低于完整 remesh。
 */
TEST_CASE("tiger 1.5 loop check only", "[loop][ship]")
{
	TiGER::readModelParameters readmodel_args;
	const std::string geo_path = find_first_existing_path(
		{"../models/ship/kcs.step", "../../models/ship/kcs.step", "models/ship/kcs.step"});

	if (geo_path.empty()) {
		WARN("No geometry file found, skip this case.");
		return;
	}

	TiGER::Geometry Geo;
	TiGER::readGeometry(geo_path, Geo, readmodel_args);

	TiGER::CurveParameters cv_args;
	std::vector<TiGER::LineMesh> segments(Geo.curves_.size());
	TiGER::SizingFunction size_fn =
		[](const double&, const double&, const double&) { return 1.0; };

	for (int i = 0; i < static_cast<int>(Geo.curves_.size()); i++) {
		TiGER::discretize_curve::PCurve_LGrid_Legacy(
			Geo.curves_[i], size_fn, cv_args, segments[i]);
	}

	std::vector<std::vector<TiGER::LineMesh>> sf_boundary(Geo.surfaces_.size());
	for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); i++) {
		for (int j = 0; j < static_cast<int>(Geo.topo_surf_to_curves_[i].size()); j++) {
			sf_boundary[i].push_back(segments[Geo.topo_surf_to_curves_[i][j]]);
		}
	}

	auto t0 = std::chrono::high_resolution_clock::now();

	int failed = 0;
	for (int i = 0; i < static_cast<int>(Geo.surfaces_.size()); i++) {
		std::shared_ptr<TiGER::GeometrySurface> surface = Geo.surfaces_[i];
		loop_builder::ProjectFunction proj =
			[surface](const std::array<double, 3>& xyz,
					  const double& eps,
					  const std::array<double, 2>& hint,
					  std::array<double, 2>& uv) {
				surface->projectFunction(xyz, eps, hint, uv);
			};

		const int face_idx = i;
		loop_builder::BuildLoopsOptions loop_opt;
		loop_opt.log_fn = [face_idx](const std::string& msg) {
			std::cout << "    [Face " << face_idx << "] " << msg << std::endl;
		};

		std::cout << "  Face " << i << " start"
				  << " (curves=" << Geo.topo_surf_to_curves_[i].size() << ")"
				  << std::endl;
		auto tf0 = std::chrono::high_resolution_clock::now();

		const loop_builder::BuildLoopsResult res =
			loop_builder::build_surface_loops(sf_boundary[i], proj, loop_opt);

		auto tf1 = std::chrono::high_resolution_clock::now();
		double face_sec = std::chrono::duration<double>(tf1 - tf0).count();

		if (!res.ok) {
			std::cout << "  Face " << i << " FAILED (" << face_sec << "s): "
					  << res.message << std::endl;
			++failed;
		} else {
			int outer_num = 0;
			for (std::size_t lid = 0; lid < res.loops.size(); ++lid) {
				if (res.loops[lid].is_outer) ++outer_num;
			}
			std::cout << "  Face " << i << " ok (" << face_sec << "s)"
					  << " | loops=" << res.loops.size()
					  << " outer=" << outer_num
					  << " pts=" << res.unique_xyz.size() << std::endl;
		}
	}

	auto t1 = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double> elapsed = t1 - t0;
	std::cout << "Loop check elapsed: " << elapsed.count() << "s, "
			  << "failed faces: " << failed << std::endl;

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

TEST_CASE("myTest", "[myTest]")
{
	TiGER::readModelParameters readmodel_args;

	// 给出几个常见相对路径，自动选择第一个存在的几何文件。
	// 这样从不同运行目录启动（build/Release、build、examples）都更稳。
	std::string path_name = "A_crankcse/crankcse_cf.stp";
	const std::string geo_path = find_first_existing_path(
		{"../models/CAD_TestSet/" + path_name, "../../models/CAD_TestSet/" + path_name, "models/CAD_TestSet/" + path_name});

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

	// 以下调试信息均输出到文件。
	std::ofstream dbg_file("debug_connectivity.txt");

	bool fl = 1;
	std::vector<std::string> rec;
	std::vector<std::vector<TiGER::LineMesh>> sf_boundary(Geo.surfaces_.size());
	for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); i++) {
		for (int j = 0; j < static_cast<int>(Geo.topo_surf_to_curves_[i].size()); j++) {
			sf_boundary[i].push_back(segements[Geo.topo_surf_to_curves_[i][j]]);
		}
		// 按绕环连接顺序打印：识别多个独立闭环（外环 + 内孔）
		dbg_file << "Surface " << i << " has " << sf_boundary[i].size()
				  << " boundary curves (reordered by connectivity):" << std::endl;
		{
			const std::size_t n = sf_boundary[i].size();
			std::vector<bool> used(n, false);

			auto pt_dist = [](const std::array<double,3>& a, const std::array<double,3>& b) {
				double dx=a[0]-b[0], dy=a[1]-b[1], dz=a[2]-b[2];
				return std::sqrt(dx*dx+dy*dy+dz*dz);
			};

			// 找下一个未使用的起始曲线
			int loop_id = 0;
			for (std::size_t seed = 0; seed < n; ++seed) {
				if (used[seed]) continue;

				// 新的一个环
				std::vector<std::pair<std::size_t, bool>> loop_order;
				loop_order.push_back(std::make_pair(seed, false));
				used[seed] = true;

				// 贪心延伸，但一旦接近环起点就停止
				const std::array<double,3>& loop_start =
					sf_boundary[i][seed].coord.front();

				while (true) {
					std::size_t cur_idx = loop_order.back().first;
					bool        cur_rev = loop_order.back().second;
					const std::array<double,3>& cur_end = cur_rev
						? sf_boundary[i][cur_idx].coord.front()
						: sf_boundary[i][cur_idx].coord.back();

					// 如果当前末端已回到环起点，环闭合
					if (loop_order.size() > 1 && pt_dist(cur_end, loop_start) < 1e-6)
						break;

					std::size_t best_idx = n; // 无效哨兵
					bool best_rev = false;
					double best_dist = 1e300;

					for (std::size_t k = 0; k < n; ++k) {
						if (used[k]) continue;
						double d_start = pt_dist(cur_end, sf_boundary[i][k].coord.front());
						double d_end   = pt_dist(cur_end, sf_boundary[i][k].coord.back());
						if (d_start < best_dist) { best_dist = d_start; best_idx = k; best_rev = false; }
						if (d_end   < best_dist) { best_dist = d_end;   best_idx = k; best_rev = true;  }
					}

					// 没有未用的曲线了，或者最近的已经很远（属于另一个环）
					if (best_idx == n || best_dist > 1.0) break;

					used[best_idx] = true;
					loop_order.push_back(std::make_pair(best_idx, best_rev));
				}

				// 打印本环
				dbg_file << "  --- Loop " << loop_id++ << " ("
						  << loop_order.size() << " curves) ---" << std::endl;
				std::array<double,3> prev_end = {0.0, 0.0, 0.0};
				for (std::size_t step = 0; step < loop_order.size(); ++step) {
					std::size_t idx = loop_order[step].first;
					bool        rev = loop_order[step].second;
					const TiGER::LineMesh& lm = sf_boundary[i][idx];
					const std::array<double,3>& p0 = rev ? lm.coord.back()  : lm.coord.front();
					const std::array<double,3>& p1 = rev ? lm.coord.front() : lm.coord.back();

					dbg_file << "    [" << step << "] orig_idx=" << idx
							  << (rev ? "(rev)" : "     ")
							  << " pts=" << lm.coord.size()
							  << "  start=(" << p0[0] << ", " << p0[1] << ", " << p0[2] << ")"
							  << "  end=("   << p1[0] << ", " << p1[1] << ", " << p1[2] << ")";
					if (step > 0) {
						double gap = pt_dist(prev_end, p0);
						dbg_file << "  gap=" << gap;
						if (gap < 1e-6) {
							dbg_file << " [OK]";
						}
						else {
							dbg_file << " -----[GAP!]-----";
							fl = 0;
							rec.push_back("Surface " + std::to_string(i) + " loop " + std::to_string(loop_id-1)
								+ ": gap between orig_idx=" + std::to_string(loop_order[step-1].first)
								+ " and orig_idx=" + std::to_string(idx)
								+ " and gap is " + std::to_string(gap));
						}
					}
					dbg_file << std::endl;
					prev_end = p1;
				}
				// 检查本环首尾闭合
				{
					const std::array<double,3>& first_pt = loop_order.front().second
						? sf_boundary[i][loop_order.front().first].coord.back()
						: sf_boundary[i][loop_order.front().first].coord.front();
					double close_gap = pt_dist(prev_end, first_pt);
					dbg_file << "    [close gap] = " << close_gap;
					if (close_gap < 1e-6) {
						dbg_file << " [CLOSED]";
					}
					else {
						dbg_file << " -----[OPEN!]-----";
						fl = 0;
						rec.push_back("Surface " + std::to_string(i) + " loop " + std::to_string(loop_id-1) + " is not closed.");
					}
					dbg_file << std::endl;
				}
			}
		}
	}
	if(!fl){
		std::cout << "--------------------Find !!!!!" << std::endl;
		for(const auto& s : rec){
			std::cout << s << std::endl;
		}
	}
}


