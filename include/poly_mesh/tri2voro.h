#ifndef __TIGER_TRI2VORO_H__
#define __TIGER_TRI2VORO_H__


#include "polymesh_data_struct.h"
#include "polymesh_data_for_bl.h"
#include "prisms.h"
#include "cgns_io.h"

namespace TiGER {
    namespace voromesh{
        Tiger_API void tir2voro(TiGER::VolumeMesh& volMesh, 
                                polyMesh& outMesh, 
                                double featureAngle = 60.0, 
                                bool exist_nonmanifold_edge = false);

        Tiger_API void tir2voro_prism(TiGER::VolumeMesh& volMesh,
                                    polyMesh& outMesh,
                                    double featureAngle = 60.0);
    }
}


#endif