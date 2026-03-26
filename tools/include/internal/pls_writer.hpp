#pragma once
#include "common/mesh_data_struct.h"
#include "internal/mesh_io_factory.hpp"
#include "internal/tools_utils.hpp"
#include "list_to_matrix.hpp"
#include "matrix_to_list.hpp"
#include "path_info.h"

#include <chrono>
#include <iomanip>
#include <sstream>

namespace TiGER {
class PLSWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(CGNSWriter);

        writePLS(path, mesh);

        lastWriteTime_ = TiGER_TIMER_END_SEC(CGNSWriter);
        return true;
    }
    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(CGNSWriter);

        TiGER_ERROR() << "Currently, multi-grid writing for PLS is not supported\n";
        lastWriteTime_ = TiGER_TIMER_END_SEC(CGNSWriter);
        return true;
    }
    std::string about() { return "PLSWriter"; }

private:
    bool writePLS(const std::string &fileName, const Mesh &mesh)
    {
        const CellBlock *cells = mesh.cells.data();
        auto cellsDatas = cells->data;
        auto facetMark = mesh.cellMi.at("facet_mark");
        // 1. 检查是否为三角形网格
        if (cellsDatas[0].size() != 3 && cellsDatas[0].size() != 4) {
            std::cerr
                << "Unsupported format for .pls file. Only triangles (3 vertices) or quads (4 "
                   "vertices) supported."
                << "\n";
            return false;
        }

        // 2. 打开输出文件
        std::cout << "Writing mesh to - " << fileName << "\n";
        std::ofstream fout(fileName);
        if (!fout) {
            std::cerr << "Write PLS file failed. - " << fileName << "\n";
            return false;
        }

        // 3. 写入文件头（面片数 顶点数 0 0 0 0）
        fout << cellsDatas.size() << " " << mesh.points.rows() << " 0 0 0 0\n";

        // 4. 处理面片标记
        int minmask = std::numeric_limits<int>::max();
        if (facetMark.rows() == 0) {
            minmask = 0; // 无标记数据时默认0
        } else {
            // 查找最小标记值
            for (int i = 0; i < facetMark.rows(); ++i) {
                minmask = std::min(facetMark(i, 0), minmask);
            }
        }
        int diff = 1 - minmask; // 计算标记偏移量（使最小标记为1）

        // 5. 写入顶点数据（1-based）
        fout.precision(15); // 设置高精度输出
        for (int i = 0; i < mesh.points.rows(); ++i) {
            fout << i + 1 << " " << mesh.points(i, 0) << " " << mesh.points(i, 1) << " "
                 << mesh.points(i, 2) << "\n";
        }

        // 6. 写入面片数据（1-based）
        for (int i = 0; i < cellsDatas.size(); ++i) {
            fout << i + 1 << " ";

            // 写入顶点索引
            for (int j = 0; j < cellsDatas[i].size(); ++j) {
                fout << cellsDatas[i][j] + 1 << " ";
            }

            // 写入面片标记（如有）
            if (facetMark.rows() > i && facetMark.cols() >= 1) {
                fout << facetMark(i, 0) + diff; // 应用标记偏移
            } else {
                fout << 1;                      // 默认标记值
            }
            fout << "\n";
        }

        return true;
    }
};
} // namespace TiGER
