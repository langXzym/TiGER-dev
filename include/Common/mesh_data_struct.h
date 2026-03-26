#pragma once

#include "boundary_condition_map.hpp"
#include "definitions.h"

#include <array>
#include <functional>
#include <map>
#include <unordered_set>
#include <vector>
#include <set>
#include <unordered_map>

// Macro definitions to simplify type and attribute definitions
#define DEFINE_VECTOR_ATTRIBUTE(type, name, comment) \
    std::vector<type> attribute_##name; /* comment */

#define TIGER_DEFINE_ARRAY_TYPE(type, dim, alias) typedef std::array<type, dim> alias;

// Commonly used type aliases
TIGER_DEFINE_ARRAY_TYPE(double, 2, arrayd2) // std::array<double, 2>
TIGER_DEFINE_ARRAY_TYPE(double, 3, arrayd3) // std::array<double, 3>
TIGER_DEFINE_ARRAY_TYPE(double, 4, arrayd4) // std::array<double, 4>
TIGER_DEFINE_ARRAY_TYPE(int, 2, arrayi2)    // std::array<int, 2>
TIGER_DEFINE_ARRAY_TYPE(int, 3, arrayi3)    // std::array<int, 3>
TIGER_DEFINE_ARRAY_TYPE(int, 4, arrayi4)    // std::array<int, 4>
TIGER_DEFINE_ARRAY_TYPE(int, 5, arrayi5)    // std::array<int, 5>
TIGER_DEFINE_ARRAY_TYPE(int, 6, arrayi6)    // std::array<int, 6>
TIGER_DEFINE_ARRAY_TYPE(int, 8, arrayi8)    // std::array<int, 8>
TIGER_DEFINE_ARRAY_TYPE(bool, 2, arrayb2)   // std::array<bool, 2>

namespace TiGER {

// Enum: Types of boundary conditions

// Struct: Boundary condition with additional properties
struct SurfaceBoundaryCondition {
    BoundaryCondition bctype;
    double delta; // Additional floating-point property for the boundary
};

// Struct: Line mesh
/**
 * @brief Represents a 3D line mesh data structure, with sequential point positions.
 */
struct LineMesh {
    // Attributes
    std::vector<arrayd3> coord;               // Array of point coordinates
    std::vector<double> para_coord;           // Array of parameterized point coordinates
    std::vector<std::array<int, 2>> segments; // Line segment information
    std::vector<int> regions;                 // Array of region or face ID information
    std::vector<arrayd3> point_normal;        // Array of point normals

    // Boundary condition
    SurfaceBoundaryCondition boundary_condition;
};

// Struct: Surface mesh
/**
 * @brief Represents a 3D surface mesh data structure.
 */
struct SurfaceMesh {
    // Attributes
    std::vector<arrayd3> coords;           // Array of point coordinates (mandatory)
    std::vector<std::array<double, 2>> uv; // Array of UV coordinates
    std::vector<std::array<int, 2>> edges; // Array of edges
    std::vector<std::array<int, 3>> tris;  // Array of triangular faces
    std::vector<std::array<int, 4>> quads; // Array of quadrilateral faces
    std::vector<int> regions;              // Array of face ID information
    std::vector<std::set<int>> regions_set;       // Array of point region information
    std::vector<int> uv_regions;           // Array of UV region information

    // Deprecated attributes, with recommended replacements
    [[deprecated("Use attribute_point_normal instead.")]]
    std::vector<arrayd3> point_normal;          // Array of point normals (deprecated)
    [[deprecated("Use attribute_cell_normal instead.")]]
    std::vector<arrayd3> facet_normal;          // Array of face normals (deprecated)
    [[deprecated("Use attribute_cell_id instead.")]]
    std::vector<int> attribute_int;             // Array of integer attributes (deprecated)
    [[deprecated("Use attribute_point_size instead.")]]
    std::vector<double> point_attribute_double; // Array of floating-point attributes (deprecated)

    // Recommended new attributes
    DEFINE_VECTOR_ATTRIBUTE(int, cell_int, Array of cell Integer attribute)
    DEFINE_VECTOR_ATTRIBUTE(double, point_double, Array of point Double attribute)
    DEFINE_VECTOR_ATTRIBUTE(double, cell_double, Array of cell Double attribute)
    DEFINE_VECTOR_ATTRIBUTE(arrayd3, point_normal, Array of point normals)
    DEFINE_VECTOR_ATTRIBUTE(arrayd3, cell_normal, Array of face normals)
    DEFINE_VECTOR_ATTRIBUTE(int, point_int, Array of point Integer attribute)
    DEFINE_VECTOR_ATTRIBUTE(int, cell_field_tags, Array of cell field tag)
    DEFINE_VECTOR_ATTRIBUTE(arrayd3, point_field_upper_vector, Array of point field upper_vector)

    Tiger_API SurfaceMesh &operator=(const SurfaceMesh &mesh);
    Tiger_API SurfaceMesh operator+(const SurfaceMesh &mesh) const;
    Tiger_API SurfaceMesh &operator+=(const SurfaceMesh &mesh);

    // Boundary conditions and topology
    BoundaryConditionMap bc;                            // Boundary condition mapping
    std::vector<std::vector<int>> parent_face;          // Face inheritance information
    std::vector<int> segment_id;                        // Segment IDs for edges
    std::vector<std::unordered_set<int>> v_conn_tris;   // Vertex-to-triangle connectivity
    std::vector<std::unordered_set<int>> v_conn_points; // Vertex-to-vertex connectivity
    std::unordered_map<int, std::pair<int, int>> v_linemesh_index;//map surfacemesh boundary vertex index to linemesh index//<index in surfacemesh, pair<index of linemesh,index in single linemesh>>
};

// Struct: Volume mesh
/**
 * @brief Represents a 3D volume mesh data structure.
 */
struct VolumeMesh : public SurfaceMesh {
    // Elements
    std::vector<std::array<int, 4>> tetras;   // Array of tetgrid_dt elements
    std::vector<std::array<int, 6>> prisms;   // Array of prismatic elements
    std::vector<std::array<int, 5>> pyramids; // Array of pyramidal elements
    std::vector<std::array<int, 8>> hexs;     // Array of hexahedral elements
    std::vector<std::vector<int>> polygons;   // Array of other polygonal elements
    std::vector<int> tets_regions;          // Array of tetgrid_dt region IDs

    Tiger_API VolumeMesh &operator=(const VolumeMesh &mesh);
    Tiger_API VolumeMesh operator+(const VolumeMesh &mesh) const;
    Tiger_API VolumeMesh &operator+=(const VolumeMesh &mesh);
};

// Struct: Parallel volume mesh
/**
 * @brief Represents a parallel 3D volume mesh data structure.
 */
struct ParallelVolumeMesh : public VolumeMesh {
    std::vector<long long> local_to_global; // Array mapping local indices to global indices
};

} // namespace TiGER
