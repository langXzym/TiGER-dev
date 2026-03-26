#ifndef _POLYMESH_PRISMS_H_
#define _POLYMESH_PRISMS_H_

#include "../../include/tiger.h"

void getPrismsArray (const std::vector<std::array<int, 6>>& prisms, std::vector<std::vector<std::array<int, 3>>>& prisms_array);
TiGER::SurfaceMesh getSurfaceMesh(std::vector<std::vector<std::array<int, 3>>>& prisms_array, const std::vector<std::array<double,3>>& coords);

#endif