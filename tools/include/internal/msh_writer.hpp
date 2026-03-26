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
class MSHWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(CGNSWriter);

        writeMESH(path, mesh);

        lastWriteTime_ = TiGER_TIMER_END_SEC(CGNSWriter);
        return true;
    }
    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(CGNSWriter);

        TiGER_ERROR() << "Currently, multi-grid writing for Msh is not supported\n";
        lastWriteTime_ = TiGER_TIMER_END_SEC(CGNSWriter);
        return true;
    }
    std::string about() { return "MshWriter"; }

private:
    bool writeMESH(const std::string &fileName, const TiGER::Mesh &mesh)
    {
        // 1. 准备数据
        const int nPoints = mesh.points.rows();
        const int POINT_DIM = mesh.points.cols();
        const CellBlock *cells = mesh.cells.data();
        auto cellsDatas = cells->data;
        auto facetMark = mesh.cellMi.at("facet_mark");

        // 统计三角形和四边形数量
        int nTriCells = 0;
        int nQuadCells = 0;

        for (int i = 0; i < cellsDatas.size(); ++i) {
            auto a = cellsDatas[0];
            if (cellsDatas[i].size() == 3 ||
                (cellsDatas[i].size() == 4 && cellsDatas[i][3] == -1)) {
                nTriCells++;
            } else if (cellsDatas[i].size() == 4) {
                nQuadCells++;
            }
        }

        // 2. 打开输出文件
        std::ofstream fout(fileName);
        if (!fout) {
            std::cerr << "Write MESH file failed. - " << fileName << "\n";
            return false;
        }
        std::cout << "Writing mesh to - " << fileName << "\n";

        // 3. 写入文件头
        fout << "MeshVersionFormatted 1\n";
        fout << "Dimension " << POINT_DIM << "\n";

        // 4. 写入顶点数据
        fout << "Vertices\n";
        fout << nPoints << "\n";
        for (int i = 0; i < nPoints; ++i) {
            for (int j = 0; j < POINT_DIM; ++j) {
                fout << cellsDatas[i][j] << " ";
            }
            fout << i + 1 << "\n";
        }
        // 5. 写入三角形面片
        if (nTriCells > 0) {
            fout << "Triangles\n";
            fout << nTriCells << "\n";
            for (int i = 0; i < cellsDatas.size(); ++i) {
                if (cellsDatas[i][3] == -1) {
                    for (int j = 0; j < 3; ++j) {
                        fout << cellsDatas[i][j] + 1 << " ";
                    }
                    fout << facetMark(i, 0) << "\n";
                }
            }
        }

        // 6. 写入四边形面片
        if (nQuadCells > 0) {
            fout << "Quadrilaterals\n";
            fout << nQuadCells << "\n";

            for (int i = 0; i < cellsDatas.size(); ++i) {
                if (cellsDatas[i][3] != -1) {
                    for (int j = 0; j < 4; ++j) {
                        fout << cellsDatas[i][j] + 1 << " ";
                    }
                    fout << facetMark(i, 0) << "\n";
                }
            }
        }

        return 1;
    }
};
} // namespace TiGER
