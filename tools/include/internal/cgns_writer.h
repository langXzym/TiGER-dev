#pragma once
#include "mesh_writer.h"

#include "cgns_common.h"
#include "cgns_exponents.h"
#include "cgns_file.h"
#include "cgns_section.h"
#include "cgns_units.h"
#include "common/exception.hpp"
#include "tools_utils.hpp"

namespace TiGER {

class Tiger_INTERNAL CGNSWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args);
    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &args);

    std::string about();

private:
    void parseParameters(const TiGER::IOParameters &args);

    void write(const std::string &path, const TiGER::Mesh &mesh);
    void write(const std::string &path, const std::vector<TiGER::Mesh> &meshs);

    void writeCoord(TiGER::CGNSZone &zone, const Eigen::MatrixX3d &V);

    void writeSection(TiGER::CGNSZone &zone, const TiGER::Mesh &mesh);

    void writeSection(TiGER::CGNSZone &zone, const std::vector<TiGER::Mesh> &meshs);

    void writeVectexBC(TiGER::CGNSZone &zone, const TiGER::Mesh &mesh);

    /**
     * @brief
     * size[0] 顶点数
     * size[1] 最高阶单元数
     * size[2]
     * 对于非结构化网格，如果节点在内部节点和边界节点之间进行了排序，则为边界节点数量，否则为0
     */
    std::array<cgsize_t, 3> getSize(const TiGER::Mesh &mesh, int cellDim);
    std::array<cgsize_t, 3> getSize(const std::vector<TiGER::Mesh> &meshs, int cellDim);

    int getCellDim(const TiGER::Mesh &mesh);

    bool extractOneType(const std::vector<TiGER::CellBlock> &cells,
                        CGNS_ENUMT(ElementType_t) type,
                        std::string &name,
                        std::vector<cgsize_t> &elements);

    void extractBCFromElement(const TiGER::BoundaryConditionMap &bcMap,
                              TiGER::CGNSZone &zone,
                              const Eigen::MatrixXi &entityIds,
                              std::vector<CGNS_ENUMV(BCType_t)> &bcTypes,
                              std::unordered_map<std::string, std::vector<cgsize_t>> &bcList);

private:
    struct {
        int fileType = CG_FILE_HDF5;
        bool mixed = true;
        bool writeBC = true;
        bool singleZone = false;
        CGNS_ENUMV(DataType_t) precision = CGNS_ENUMT(RealDouble);
    } args_;
};
} // namespace TiGER
