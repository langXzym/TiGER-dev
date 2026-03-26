#pragma once
#ifndef CREATE_GEOMETRY_OUR_H_
#define CREATE_GEOMETRY_OUR_H_
#include "./geometry_interface_parameters.h"
#include "common/alias.h"
#include "common/definitions.h"
#include "common/mesh_data_struct.h"
#include "liwgeom/geometry_data_struct.h"


namespace TiGER {
/**
 * @brief 读取几何到内存中
 *
 * @param[in] filename 读入文件名，目前只支持部分iges
 **/
Tiger_API void Read_Model_Embedded(const std::string &filename,
                                   TiGER::Geometry &liwgeom,
                                   const readModelParameters &args);

} // namespace TiGER
#endif
