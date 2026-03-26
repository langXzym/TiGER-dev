#pragma once

#include "common/mesh_data_struct.h"

// #include "tgrid_lobr/tmeshsurf_opt_parameters.h"

namespace TiGER {

/**
 * @brief 检测需要重新划分网格的区块
 * @param[in, out] surf 检测到输入表面的网格质量较差后，移除该部分
 * @param[in] minimumAngle 最小可接受夹角
 * @param[in] maximumAngle 最大可接受夹角
 */
// Tiger_API bool recognizeParticialRemesh(TiGER::SurfaceMesh &surf,
//                                         TiGER::TMeshSurfRemeshParameter &args,
//                                         double minimumAngle = 30.0,
//                                         double maximumAngle = 150.0);

Tiger_API bool recognizeParticialRemesh(TiGER::SurfaceMesh &surf,
                                        std::vector<TiGER::SurfaceMesh> &needRemeshs,
                                        double maxnAspectRatio = 20.0,
                                        int depth = 2);
} // namespace TiGER
