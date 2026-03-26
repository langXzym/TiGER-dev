/**
 * @file leak_detection.h
 * @author XuJianqi (solaxjq@163.com)
 * @brief 计算网格泄漏路径
 * @version 0.1
 * @date 2025-10-15
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#pragma once

#include <vector>
#include "tools.h"
#include "common/mesh_data_struct.h"


namespace TiGER
{
    
typedef std::vector<arrayd3> PointsList;
Tiger_API std::vector<PointsList> leak_detection_dt(
    const TiGER::SurfaceMesh &input_mesh, 
    const arrayd3 &source_point,
    const PointsList &target_points);

}