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
class FACETWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(CGNSWriter);

        writeFacet(path, mesh);

        lastWriteTime_ = TiGER_TIMER_END_SEC(CGNSWriter);
        return true;
    }
    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(CGNSWriter);

        TiGER_ERROR() << "Currently, multi-grid writing for Facet is not supported\n";
        lastWriteTime_ = TiGER_TIMER_END_SEC(CGNSWriter);
        return true;
    }
    std::string about() { return "FacetWriter"; }

private:
    bool writeFacet(const std::string &fileName, const Mesh &mesh)
    {
        const CellBlock *cells = mesh.cells.data();
        auto cellsDatas = cells->data;
        auto facetMark = mesh.cellMi.at("facet_mark");

        // 1. 检查是否为三角形网格
        if (cellsDatas[0].size() != 3) {
            std::cerr << "Unsupported format for FACET file. Only triangles (3 vertices) supported."
                      << "\n";
            return false;
        }

        // 2. 打开输出文件
        std::cout << "Writing mesh to - " << fileName << "\n";
        std::ofstream fout(fileName);
        if (!fout) {
            std::cerr << "Write FACET file failed. - " << fileName << "\n";
            return false;
        }

        // 3. 设置高精度输出
        fout.precision(std::numeric_limits<double>::digits10 + 1);

        // 4. 写入文件头
        fout << "FACET FILE V3.0 exported from Meshconverter "
                "http://10.12.220.71/tools/meshconverter\n";
        fout << "1\n";                      // 固定值
        fout << "Grid\n";                   // 网格名称
        fout << "0, 0.00 0.00 0.00 0.00\n"; // 固定格式

        // 5. 写入顶点数据
        fout << mesh.points.rows() << "\n";
        fout << mesh.points << "\n";

        // 6. 写入面片数据
        fout << "1\n";                       // 固定值
        fout << "Triangles\n";               // 面片类型
        fout << cellsDatas.size() << " 3\n"; // 面片数量和维度

        for (int i = 0; i < cellsDatas.size(); ++i) {
            // 写入面片顶点索引（1-based）
            fout << " " << cellsDatas[i][0] + 1 << " " << cellsDatas[i][1] + 1 << " "
                 << cellsDatas[i][2] + 1 << " 0 ";

            // 写入面片标记（如有则使用，否则为0）
            if (facetMark.rows() > i && facetMark.cols() >= 1) {
                fout << facetMark(i, 0);
            } else {
                fout << "0";
            }

            // 写入面片ID（1-based）
            fout << " " << i + 1 << "\n";
        }

        return true;
    }
};
} // namespace TiGER
