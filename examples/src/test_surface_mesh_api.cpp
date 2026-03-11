#define CATCH_CONFIG_MAIN

#include "catch.hpp"
#include "endpoint_dedup.hpp"
#include "surface_mesh_utils.hpp"
#include "tiger.h"

#include <array>
#include <chrono>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

// ============================================================
// 内部辅助工具
// ============================================================

namespace {

/// 从候选路径列表中返回第一个存在的文件路径
auto find_first_existing_path(const std::vector<std::string>& candidates) -> std::string
{
    for (const auto& p : candidates) {
        std::ifstream ifs(p.c_str(), std::ios::in);
        if (ifs.good()) return p;
    }
    return "";
}

/**
 * @brief 用"超大尺寸"粗离散曲线，估算模型 bbox 对角线长度
 *
 * 用途：当外部未提供尺寸场时，自动推导合理的默认尺寸值。
 */
static double estimate_model_diag(TiGER::Geometry& Geo)
{
    TiGER::CurveParameters cv_args;
    TiGER::SizingFunction huge_fn =
        [](const double&, const double&, const double&) { return 1e18; };

    std::array<double, 3> lo = { 1e300,  1e300,  1e300};
    std::array<double, 3> hi = {-1e300, -1e300, -1e300};

    for (int i = 0; i < static_cast<int>(Geo.curves_.size()); ++i) {
        TiGER::LineMesh lm_tmp;
        TiGER::discretize_curve::PCurve_LGrid_Legacy(
            Geo.curves_[i], huge_fn, cv_args, lm_tmp);
        for (const auto& pt : lm_tmp.coord) {
            for (int d = 0; d < 3; ++d) {
                lo[d] = std::min(lo[d], pt[d]);
                hi[d] = std::max(hi[d], pt[d]);
            }
        }
    }
    const double dx = hi[0] - lo[0], dy = hi[1] - lo[1], dz = hi[2] - lo[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

static void save_face_meshes(const std::vector<TiGER::SurfaceMesh>& face_meshes,
                             const int attempt)
{
    for (int i = 0; i < static_cast<int>(face_meshes.size()); ++i) {
        if (face_meshes[i].tris.empty()) continue;

        const std::string file_name =
            "output_surface_face_" + std::to_string(i) +
            "_attempt_" + std::to_string(attempt) + ".vtk";
        TiGER::writeMesh(file_name, face_meshes[i]);
    }
}

/**
 * @brief 当 detect_loops 返回 ok=false 时，输出诊断信息并同步保存日志。
 *
 * 输出内容：
 *   1. boundaries：每条原始 LineMesh 的 pts/segs 概况
 *   2. loops：已找到的闭环 pts/segs 概况
 *   3. dangling chains：悬挂链各节点坐标及分段长度
 *   4. gap analysis：每条悬挂链两端自由端，搜索全局最近邻，
 *      报告 gap 值、gap/eps 比率及建议的最小 eps；
 *      若最近邻也是另一条链的自由端，则标注"可能预期配对"。
 * 日志文件：debug_face_<face_idx>_loop_fail.log（同运行目录）
 */
static void dump_loop_fail_diag(
    int                                           face_idx,
    const std::vector<TiGER::LineMesh>&           boundary,
    const endpoint_dedup::LoopDetectionResult&    res)
{
    std::ostringstream buf;
    const auto& coords = res.dedup.canonical_coords;
    const double eps   = res.dedup.merge_tol_used;

    buf << "[DBG] Face " << face_idx << " -- " << res.message << "\n";
    buf << "[DBG]   eps=" << eps
        << "  merges=" << res.dedup.num_merges
        << "  total_pts=" << res.dedup.num_endpoints << "\n";

    // 1) boundaries
    buf << "[DBG]   boundaries (" << boundary.size() << "):\n";
    for (int k = 0; k < static_cast<int>(boundary.size()); ++k) {
        const auto& lm = boundary[k];
        buf << "[DBG]     boundary[" << k << "] pts=" << lm.coord.size()
            << "  segs=" << lm.segments.size() << "\n";
        for(auto seg : lm.segments) {
            buf << "[DBG]         segments[" << "(" << lm.coord[seg[0]][0] << "," << lm.coord[seg[0]][1] << "," << lm.coord[seg[0]][2] << ")"
                << " -> " << "(" << lm.coord[seg[1]][0] << "," << lm.coord[seg[1]][1] << "," << lm.coord[seg[1]][2] << ")"
                << "]\n";
        }
    }

    // 2) loops
    buf << "[DBG]   loops (" << res.loops_lm.size() << "):\n";
    for (int li = 0; li < static_cast<int>(res.loops_lm.size()); ++li) {
        const auto& lm = res.loops_lm[li];
        buf << "[DBG]     loop[" << li << "] pts=" << lm.coord.size()
            << "  segs=" << lm.segments.size() << "\n";
        for(auto seg : lm.segments) {
            buf << "[DBG]         segments[" << "(" << lm.coord[seg[0]][0] << "," << lm.coord[seg[0]][1] << "," << lm.coord[seg[0]][2] << ")"
                << " -> " << "(" << lm.coord[seg[1]][0] << "," << lm.coord[seg[1]][1] << "," << lm.coord[seg[1]][2] << ")"
                << "]\n";
        }
    }

    // 3) dangling chains
    buf << "[DBG]   dangling chains (" << res.dangling_chains_lm.size() << "):\n";
    for (int ci = 0; ci < static_cast<int>(res.dangling_chains_lm.size()); ++ci) {
        const auto& lm = res.dangling_chains_lm[ci];
        buf << "[DBG]     chain[" << ci << "] pts=" << lm.coord.size()
            << "  segs=" << lm.segments.size() << "\n";
        for (int ki = 0; ki < static_cast<int>(lm.coord.size()); ++ki) {
            const auto& p = lm.coord[ki];
            buf << "[DBG]       [" << ki << "] ("
                << p[0] << "," << p[1] << "," << p[2] << ")";
            if (ki > 0) {
                const auto& q = lm.coord[ki - 1];
                const double dx=p[0]-q[0], dy=p[1]-q[1], dz=p[2]-q[2];
                buf << "  len=" << std::sqrt(dx*dx+dy*dy+dz*dz);
            }
            buf << "\n";
        }
    }

    // 4) gap analysis
    // 对每条悬挂链的两个自由端（chain[0] 和 chain.back()），在所有规范节点中
    // 搜索最近邻（排除自身所在链上的节点），报告间距与 eps 的关系。
    if (!res.dangling_chains.empty() && !coords.empty()) {
        // 收集所有自由端 {node_id, chain_idx}
        struct FreeEnd { int node; int chain; };
        std::vector<FreeEnd> free_ends;
        for (int ci = 0; ci < static_cast<int>(res.dangling_chains.size()); ++ci) {
            const auto& ch = res.dangling_chains[ci];
            free_ends.push_back({ch.front(), ci});
            if (static_cast<int>(ch.size()) > 1)
                free_ends.push_back({ch.back(), ci});
        }

        buf << "[DBG]   gap analysis:\n";
        for (const auto& fe : free_ends) {
            const auto& pa = coords[fe.node];
            double      min_dist = std::numeric_limits<double>::max();
            int         nearest  = -1;

            // 遍历所有规范节点，排除自身链上的节点
            const auto& same_chain = res.dangling_chains[fe.chain];
            for (int j = 0; j < static_cast<int>(coords.size()); ++j) {
                if (j == fe.node) continue;
                // 跳过同一条链上的其他节点
                if (std::find(same_chain.begin(), same_chain.end(), j)
                        != same_chain.end()) continue;
                const auto& pb = coords[j];
                const double dx=pb[0]-pa[0], dy=pb[1]-pa[1], dz=pb[2]-pa[2];
                const double d = std::sqrt(dx*dx+dy*dy+dz*dz);
                if (d < min_dist) { min_dist = d; nearest = j; }
            }
            if (nearest < 0) continue;

            // 检查最近邻是否也是某条链的自由端
            int pair_chain = -1;
            for (const auto& other : free_ends) {
                if (other.node == nearest && other.chain != fe.chain) {
                    pair_chain = other.chain;
                    break;
                }
            }

            buf << "[DBG]     chain[" << fe.chain << "] end node=" << fe.node
                << " (" << pa[0] << "," << pa[1] << "," << pa[2] << ")"
                << "  ->  nearest=" << nearest
                << "  gap=" << min_dist
                << "  gap/eps=" << (eps > 0.0 ? min_dist / eps : 0.0)
                << "  eps_needed>=" << min_dist * 1.01;
            if (pair_chain >= 0)
                buf << "  [← chain[" << pair_chain << "] free-end, likely intended pair]";
            buf << "\n";
        }
    }

    // 同步输出到 stderr 和日志文件（examples/log/）
    std::cerr << buf.str();
    const std::string log_name =
        "../../log/debug_face_" + std::to_string(face_idx) + "_loop_fail.log";
    std::ofstream ofs(log_name);
    if (ofs) {
        ofs << buf.str();
        std::cerr << "[DBG]   log -> " << log_name << "\n";
    }
}

// ============================================================
// 面网格生成 API 主流程
// ============================================================

/**
 * @brief 面网格生成 API
 *
 * 完整流程：
 *   1. 读取模型
 *   2. 构建尺寸场（未传入时自动构建自适应尺寸场）
 *   3. 预处理（每次生成前执行）：离散所有曲线 + 端点去重 + 绕环检测 + 边界自交检查
 *   4. 主循环（最多重试 params.max_scale_retries 次，每次缩小尺寸场）：
 *      a. 以当前缩放因子重新离散曲线
 *      b. 逐曲面尝试 4 种算法，每种算法后检测面内相交
 *      c. 若任一曲面全部算法失败 → 缩小尺寸场，重试
 *      d. 合并所有面网格，检测总面相交
 *      e. 若总面相交不通过 → 缩小尺寸场，重试
 *   5. 成功时将结果写入 output_mesh
 *
 * @param model_path  几何模型路径
 * @param size_fn_in  尺寸场（空 std::function 时自动构建）
 * @param params      控制参数
 * @param output_mesh [out] 生成的总面网格
 * @return true = 成功，false = 失败
 */
static bool generate_surface_mesh_api(
    const std::string&                              model_path,
    const TiGER::SizingFunction&                    size_fn_in,
    const surface_mesh_utils::SurfaceMeshAPIParams& params,
    TiGER::SurfaceMesh&                             output_mesh)
{
    // ------------------------------------------------------------------
    // 1. 读取模型
    // ------------------------------------------------------------------
    TiGER::Geometry Geo;
    {
        TiGER::readModelParameters rp;
        TiGER::readGeometry(model_path, Geo, rp);
    }
    if (Geo.surfaces_.empty()) {
        std::cerr << "[API] Error: no surfaces found in model: " << model_path << "\n";
        return false;
    }
    std::cout << "[API] Model loaded: "
              << Geo.curves_.size()   << " curves, "
              << Geo.surfaces_.size() << " surfaces.\n";

    // ------------------------------------------------------------------
    // 2. 构建尺寸场——未传入时自动估算
    // ------------------------------------------------------------------
    TiGER::SizingFunction size_fn = size_fn_in;
    if (!size_fn) {
        const double diag   = estimate_model_diag(Geo);
        const double target = std::max(diag / 100.0, 1e-3);
        std::cout << "[API] Auto sizing: bbox_diag=" << diag
                  << "  target_size=" << target << "\n";
        size_fn = [target](const double&, const double&, const double&) {
            return target;
        };
    }

    // ------------------------------------------------------------------
    // 3. 主循环：生成面网格，失败时缩小尺寸场重试
    //    每次重离散后都执行端点去重 + 绕环检测 + 边界自交检查。
    //    若预处理失败，则视为当前离散精度不足，继续缩小尺寸场重试。
    // ------------------------------------------------------------------
    double current_scale  = 1.0;
    const int max_retries = params.max_scale_retries;

    for (int attempt = 0; attempt <= max_retries; ++attempt) {

        if (attempt > 0) {
            current_scale *= params.scale_factor;
            std::cout << "[API] Retry " << attempt
                      << ": scale=" << current_scale << "\n";
        }

        // 构建带缩放的尺寸场
        const double sc = current_scale;
        TiGER::SizingFunction scaled_fn =
            [&size_fn, sc](const double& x, const double& y, const double& z) {
                return size_fn(x, y, z) * sc;
            };

        // 重新离散曲线（使用当前缩放后的尺寸场 scaled_fn）
        std::vector<TiGER::LineMesh> segments;
        TiGER::CurveParameters cv_args;
        segments.resize(Geo.curves_.size());
        for (int i = 0; i < static_cast<int>(Geo.curves_.size()); ++i) {
            TiGER::discretize_curve::PCurve_LGrid_Legacy(
                Geo.curves_[i], scaled_fn, cv_args, segments[i]);
            std::cout << "-----------------[API] Curve----------------- " << i << " discretized: ";
            std::cout << segments[i].coord.size() << " pts, "
                 << segments[i].segments.size() << " segs for curve " << i << "\n";
        }

        std::vector<std::vector<TiGER::LineMesh>> sf_boundary;
        sf_boundary.assign(Geo.surfaces_.size(), {});
        for (int i = 0; i < static_cast<int>(Geo.topo_surf_to_curves_.size()); ++i) {
            for (int j : Geo.topo_surf_to_curves_[i]) {
                sf_boundary[i].push_back(segments[j]);
            }
        }

        // --------------------------------------------------------------
        // 预处理：端点去重 + 绕环检测（每一轮重离散后均需执行）
        // --------------------------------------------------------------
        bool loop_ok = true;
        for (int i = 0; i < static_cast<int>(Geo.surfaces_.size()); ++i) {
            endpoint_dedup::LoopDetectionResult res =
                endpoint_dedup::detect_loops(sf_boundary[i]);
            if (!res.ok) {
                std::cerr << "[API] Face " << i
                          << " loop detection FAILED: " << res.message
                          << " -- preprocessing failed.\n";
                dump_loop_fail_diag(i, sf_boundary[i], res);
                loop_ok = false;
                break;
            }
            // detect_loops 已就地修改 sf_boundary[i] 的端点坐标（写回规范值），无需额外赋值

            if (!surface_mesh_utils::check_boundary_self_intersection(Geo.surfaces_[i], sf_boundary[i])) {
                std::cerr << "[API] Face " << i
                          << " boundary self-intersection check FAILED"
                          << " -- preprocessing failed.\n";
                loop_ok = false;
                break;
            }
        }
        if (!loop_ok) {
            if (attempt < max_retries) {
                std::cout << "[API] Preprocess failed, will retry with smaller size.\n";
                continue;
            } else {
                std::cerr << "[API] All retries exhausted; preprocessing failed.\n";
                return false;
            }
        }

        std::cout << "[API] Preprocess passed for all "
                  << Geo.surfaces_.size() << " surfaces (attempt " << attempt << ").\n";

        // 逐曲面生成面网格
        std::vector<TiGER::SurfaceMesh> face_meshes(Geo.surfaces_.size());
        bool all_ok = true;

        for (int i = 0; i < static_cast<int>(Geo.surfaces_.size()); ++i) {
            std::cout << "[API]  Face " << i
                      << " (curves=" << sf_boundary[i].size() << ") ...\n";

            auto&       surface = Geo.surfaces_[i];
            const auto& bnd     = sf_boundary[i];
            TiGER::SurfaceMesh& mesh = face_meshes[i];
            bool face_ok = false;

            // --------- 算法 1: AFT ---------
            if (!face_ok) {
                TiGER::SurfaceMesh aft_out;
                if (surface_mesh_utils::try_aft(surface, bnd, scaled_fn, aft_out)) {
                    if (surface_mesh_utils::check_face_self_intersection(aft_out)) {
                        mesh = aft_out;
                        face_ok = true;
                        std::cout << "[API]   Face " << i
                                  << " OK via AFT (tris=" << mesh.tris.size() << ").\n";
                    } else {
                        std::cout << "[API]   Face " << i
                                  << " AFT: intersection check failed.\n";
                    }
                } else {
                    std::cout << "[API]   Face " << i << " AFT: meshing failed.\n";
                }
            }

            // --------- 算法 2: DT + Remesh ---------
            if (!face_ok) {
                TiGER::SurfaceMesh dt_out;
                if (surface_mesh_utils::try_dt_remesh(surface, bnd, scaled_fn, dt_out)) {
                    if (surface_mesh_utils::check_face_self_intersection(dt_out)) {
                        mesh = dt_out;
                        face_ok = true;
                        std::cout << "[API]   Face " << i
                                  << " OK via DT+Remesh (tris=" << mesh.tris.size() << ").\n";
                    } else {
                        std::cout << "[API]   Face " << i
                                  << " DT+Remesh: intersection check failed.\n";
                    }
                } else {
                    std::cout << "[API]   Face " << i
                              << " DT+Remesh: meshing failed.\n";
                }
            }

            if (!face_ok) {
                std::cout << "[API]   Face " << i
                          << " ALL algorithms failed.\n";
                all_ok = false;
                break; // 本轮整体失败，不再处理剩余曲面
            }
        } // end for-each surface

        if (!all_ok) {
            if (attempt < max_retries) {
                std::cout << "[API] Some faces failed, will retry with smaller size.\n";
                continue;
            } else {
                std::cerr << "[API] All retries exhausted; some faces could not be meshed.\n";
                return false;
            }
        }

        save_face_meshes(face_meshes, attempt);
        std::cout << "[API] Face meshes saved for attempt " << attempt << ".\n";

        // ------------------------------------------------------------------
        // 5. 合并所有曲面的面网格
        // ------------------------------------------------------------------
        TiGER::SurfaceMesh merged;
        TiGER::mergeMesh(face_meshes, merged);
        std::cout << "[API] Merged mesh: " << merged.tris.size() << " triangles.\n";

        // ------------------------------------------------------------------
        // 6. 总面相交检测
        // ------------------------------------------------------------------
        if (surface_mesh_utils::check_total_intersection(merged)) {
            std::cout << "[API] Total intersection check passed.\n";
            TiGER::writeMesh("output_surface_mesh.vtk", merged);
            std::cout << "[API] Saved merged surface mesh to output_surface_mesh.vtk\n";
            output_mesh = merged;
            return true;
        }

        std::cout << "[API] Total intersection check failed.\n";
        if (attempt < max_retries) {
            std::cout << "[API] Will retry with smaller size.\n";
        } else {
            std::cerr << "[API] All retries exhausted; total intersection check failed.\n";
            return false;
        }

    } // end retry loop
    
    return false;
}

} // anonymous namespace

// ============================================================
// TEST_CASE
// ============================================================

TEST_CASE("surface mesh api", "[surface_mesh_api]")
{
    // 尝试多个常见相对路径，适配不同运行目录
    const std::string model_path = find_first_existing_path({
        "../models/ship/kcs.step",
        "../../models/ship/kcs.step",
        "models/ship/kcs.step"
    });

    if (model_path.empty()) {
        WARN("No geometry file found, skip this case.");
        return;
    }

    // 构建尺寸场（此处给定固定值；传入空函数时 API 内部自动构建自适应尺寸场）
    TiGER::SizingFunction size_fn = nullptr;
    // TiGER::SizingFunction size_fn =
    //     [](const double&, const double&, const double&) { return 1.0; };

    // API 参数
    surface_mesh_utils::SurfaceMeshAPIParams params;
    params.max_scale_retries = 2;    // 失败后最多缩小尺寸场 2 次
    params.scale_factor      = 0.7;  // 每次缩小至 70%
    params.merge_tol         = 1e-6; // 合并容差

    TiGER::SurfaceMesh output_mesh;
    auto t0 = std::chrono::high_resolution_clock::now();

    const bool ok = generate_surface_mesh_api(
        model_path, size_fn, params, output_mesh);

    auto t1 = std::chrono::high_resolution_clock::now();
    const double elapsed =
        std::chrono::duration<double>(t1 - t0).count();

    std::cout << "[API] Total elapsed: " << elapsed << "s\n";

    if (ok) {
        std::cout << "[API] Success! "
                  << output_mesh.tris.size() << " triangles.\n";
    } else {
        std::cout << "[API] Failed.\n";
    }

    REQUIRE(ok);
    REQUIRE(output_mesh.tris.size() > 0);
}
