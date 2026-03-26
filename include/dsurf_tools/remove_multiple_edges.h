/**
 * @file remove_multiple_edges.h
 * @author XuJianqi (solaxjq@163.com)
 * @brief 网格多重边修复
 * @version 0.1
 * @date 2025-10-15
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#ifndef _DSURF_REMOVE_MULTIPLE_EDGES_H_
#define _DSURF_REMOVE_MULTIPLE_EDGES_H_

#include <queue>
#include "common/mesh_data_struct.h"


namespace TiGER {
namespace discrete_geometry_tool {
    Tiger_API void DSurf_Remove_Multiple_Edges(
        const SurfaceMesh &surf_in,
        SurfaceMesh &surf_out);
}
}

#endif // _DSURF_REMOVE_MULTIPLE_EDGES_H_