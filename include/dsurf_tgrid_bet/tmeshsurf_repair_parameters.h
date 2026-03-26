/**
 * @file tmeshsurf_repair_parameters.h
 * @author TaoranLiu
 * @brief Discrete Geometry Repair Parameter Configuration.
 * @version 0.2
 * @date 2025-11-30
 * 
 * @copyright Copyright (c) 2025
 * 
 */

#ifndef _TMESHSURF_REPAIR_PARAMETERS_H_
#define _TMESHSURF_REPAIR_PARAMETERS_H_

#include "../common/parameters.h"
#include "common/mesh_data_struct.h" 
#include <string>
#include <vector>

namespace TiGER {

/**
 * @brief Wrapper class for Discrete Surface Repair Parameters.
 * 
 * This class inherits from APIPara to support the framework's standard parameter 
 * setting/getting mechanisms. It controls the behavior of the discrete geometry 
 * repair algorithms, aimed at fixing dirty, non-manifold, or intersecting 
 * triangle meshes to produce watertight surfaces.
 */
class TMeshSurfParameter : public APIPara {
public:
    /// @name Debug & Logging
    /// @{

    /**
     * @brief Enable debug mode.
     * If true, intermediate files (input/output VTK) and parameter logs 
     * will be written to disk with timestamps.
     * @default false
     */
    DEFINE_SETTER(bool, tmesh_debug, TMeshSurfParameter, false);

    /**
     * @brief Log verbosity level.
     * Controls the amount of information printed to the console during execution.
     * @default 1
     */
    DEFINE_SETTER(int, tmesh_level, TMeshSurfParameter, 1);
    /// @}

    /// @name Tolerance & Precision
    /// @{

    /**
     * @brief Global repair tolerance (Relative).
     * Defines the maximum allowed deviation of the repaired surface mesh relative 
     * to the input mesh.
     * Formula: Max Deviation <= tmesh_eps * BoundingBox_Diagonal_Length.
     * @default 1e-3
     */
    DEFINE_SETTER(double, tmesh_eps, TMeshSurfParameter, 1e-3);

    /**
     * @brief Rounding / Snap-Only Mode.
     * Controls the execution flow of the repair algorithm:
     * - true: Points are converted/snapped to floating point precision (rounding), 
     *         and the algorithm exits immediately without further optimization.
     * - false: Performs full mesh optimization (repair) operations until convergence 
     *          criteria (Energy or Max Pass) are met.
     * @default true
     */
    DEFINE_SETTER(bool, tmesh_round, TMeshSurfParameter, true);
    /// @}

    /// @name Optimization Control
    /// @{

    /**
     * @brief Maximum number of optimization passes.
     * One of the termination criteria for the repair loop.
     * @default 30
     */
    DEFINE_SETTER(int, tmesh_max_pass, TMeshSurfParameter, 30);

    /**
     * @brief Maximum energy threshold.
     * One of the termination criteria. If the mesh energy (quality metric) 
     * drops below this value, optimization stops early.
     * @default 50
     */
    DEFINE_SETTER(double, tmesh_max_energy, TMeshSurfParameter, 50);
    /// @}

    /// @name Features & Operations
    /// @{

    /**
     * @brief Enable Shell Extraction.
     * If true, an outer shell is extracted from the input and stored in `shell_out`.
     * @default false
     */
    DEFINE_SETTER(bool, tmesh_shell, TMeshSurfParameter, false);
    

    /**
     * @brief Enable Warping Post-Processing.
     * Mainly used in wrapping algorithms.
     * @default false
     */
    DEFINE_SETTER(bool, tmesh_warping, TMeshSurfParameter, false);

    /**
     * @brief Skip Simplification Step.
     * If true, the simplification step in the repair process is skipped.
     * @default false
     */
    DEFINE_SETTER(bool, tmesh_skip_simplify, TMeshSurfParameter, false);

    /**
     * @brief Enforce Manifold Shell.
     * If true, ensures that the extracted shell (if enabled) is topologically manifold.
     * @default false
     */
    DEFINE_SETTER(bool, tmesh_shell_manifold, TMeshSurfParameter, false);

    /**
     * @brief Enable Voxel-based Resampling.
     * If true, performs uniform point sampling based on a voxel grid.
     * Sampling density is approximately 1/20 of the bounding box diagonal length.
     * @default false
     */
    DEFINE_SETTER(bool, tmesh_voxel, TMeshSurfParameter, false);
    /// @}

public:
    // =========================================================
    // Output Data Structures
    // =========================================================

    /**
     * @brief Output: Extracted Shell Mesh.
     * Populated if `tmesh_shell` is enabled. Contains the outer boundary of the input.
     * 
     * Member Details:
     * - coords:      Vertex coordinates (Geometry).
     * - tris:        Triangle connectivity/indices (Topology).
     * - regions:     Surface Facet IDs (Tags). An integer ID associated with each triangle.
     * - regions_set: ID Mapping Table (std::vector<std::set<int>>). 
     *                Maps the current shell's facet IDs back to the original input mesh's IDs.
     *                Used to trace which original surface patches contributed to this shell.
     */
    SurfaceMesh shell_out;

    /**
     * @brief Output: Repaired Surface Mesh.
     * The main result of the repair operation (watertight, non-intersecting).
     * 
     * Member Details:
     * - coords:      Vertex coordinates (Geometry).
     * - tris:        Triangle connectivity/indices (Topology).
     * - regions:     Surface Facet IDs (Tags). An integer ID associated with each triangle.
     * - regions_set: ID Mapping Table (std::vector<std::set<int>>).
     *                Maps the repaired surface's facet IDs back to the original input mesh's IDs.
     *                Essential for preserving boundary condition tags (e.g., Inlet, Wall) after repair.
     */
    SurfaceMesh surface_out;

    /**
     * @brief Output: Volume Mesh (Tetrahedral).
     * Generated as a byproduct if the repair process involves volumetric discretization.
     * 
     * Member Details:
     * - coords:       Vertex coordinates (Geometry).
     * - tris:         Boundary triangle connectivity (Surface Topology of the volume).
     * - regions:      Boundary Surface IDs. IDs for the triangular faces on the volume boundary.
     * - regions_set:  ID Mapping Table for the boundary surfaces (maps back to input).
     * - tetras:       Tetrahedral connectivity/indices (Volume Topology).
     * - tets_regions: Volume Element IDs (Material/Subdomain Tags). 
     *                 An integer ID associated with each tetrahedron (e.g., Fluid, Solid).
     */
    VolumeMesh vol_out;


public:
    // =========================================================
    // Helper Methods
    // =========================================================
    
    /**
     * @brief Load parameters from a log file.
     * 
     * Reads a log file generated by the debug output and populates this object.
     * Useful for reproducing specific repair configurations.
     * 
     * @param logPath Path to the .log file.
     * @return true if parsing was successful.
     */
    bool loadFromLog(const std::string& logPath);
};

} // namespace TiGER

#endif // _TMESHSURF_REPAIR_PARAMETERS_H_

