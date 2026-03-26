#pragma once

#include "io_parameters.h"
#include "path_info.h"
#include "tools_utils.hpp"

#include "cgns_reader.hpp"
#include "cgns_writer.h"
#include "mph_reader.hpp"
#include "mph_writer.hpp"
#include "obj_reader.hpp"
#include "obj_writer.hpp"
#include "ply_reader.hpp"
#include "ply_writer.hpp"
#include "stl_reader.hpp"
#include "stl_writer.hpp"
#include "vtk_42_reader.hpp"
#include "vtk_42_writer.hpp"
#include "vtk_51_reader.hpp"
#include "vtk_51_writer.hpp"
#include "pls_reader.hpp"
#include "pls_writer.hpp"
#include "msh_reader.hpp"
#include "msh_writer.hpp"
#include "ngmesh_writer.hpp"
#include "facet_writer.hpp"

#include <fstream>

namespace TiGER {
class MeshIOFactory {
public:
    static std::unique_ptr<MeshReader> createReader(const std::string &path,
                                                    const TiGER::IOType &type)
    {
        switch (type) {
            case TiGER::IOType::VTK4_2:
                return std::make_unique<VTK42Reader>();
            case TiGER::IOType::VTK5_1:
                return std::make_unique<VTK51Reader>();
            case TiGER::IOType::STL:
                return std::make_unique<STLReader>();
            case TiGER::IOType::CGNS:
                return std::make_unique<CGNSReader>();
            case TiGER::IOType::OBJ:
                return std::make_unique<OBJReader>();
            case TiGER::IOType::MPHTXT:
                return std::make_unique<MPHReader>();
            case TiGER::IOType::PLY:
                return std::make_unique<PLYReader>();
            case TiGER::IOType::MSH:
                return std::make_unique<MSHReader>();
            case TiGER::IOType::PLS:
                return std::make_unique<PLSReader>();

            default:
            {
                std::string d, b, e, f;
                TiGER::pathInfo(path, d, b, e, f);
                if (e == "vtk") {
                    std::ifstream file(path, std::ios::binary);
                    if (!file.is_open()) {
                        TiGER_ERROR("Failed to open file: %s.", path.c_str());
                        return nullptr;
                    }

                    std::string line;
                    if (!std::getline(file, line)) {
                        TiGER_INFO("Empty VTK file");
                        return nullptr;
                    }
                    line = TiGER::trim(line);

                    // 检查VTK头
                    if (line.compare(0, 22, "# vtk DataFile Version") != 0) {
                        TiGER_ERROR("Illegal VTK header");
                        return nullptr;
                    }

                    std::string version = line.substr(23);
                    if (version == "5.1") {
                        return std::make_unique<VTK51Reader>();
                    } else {
                        return std::make_unique<VTK42Reader>();
                    }
                } else if (e == "stl" || e == "STL") {
                    return std::make_unique<STLReader>();
                } else if (e == "cgns") {
                    return std::make_unique<CGNSReader>();
                } else if (e == "obj") {
                    return std::make_unique<OBJReader>();
                } else if (e == "mphtxt") {
                    return std::make_unique<MPHReader>();
                } else if (e == "ply") {
                    return std::make_unique<PLYReader>();
                } else {
                    TiGER_ERROR("Unsupported file format %d.", e.c_str());
                    return nullptr;
                }
            }
        }
    }

    static std::unique_ptr<MeshWriter> createWriter(const std::string &path,
                                                    const TiGER::IOParameters &param)
    {
        switch (param.type()) {
            case TiGER::IOType::VTK4_2:
                return std::make_unique<VTK42Writer>();
            case TiGER::IOType::VTK5_1:
                return std::make_unique<VTK51Writer>();
            case TiGER::IOType::STL:
                return std::make_unique<STLWriter>();
            case TiGER::IOType::CGNS:
                return std::make_unique<CGNSWriter>();
            case TiGER::IOType::MPHTXT:
                return std::make_unique<MPHWriter>();
            case TiGER::IOType::OBJ:
                return std::make_unique<OBJWriter>();
            case TiGER::IOType::PLY:
                return std::make_unique<PLYWriter>();
            case TiGER::IOType::MSH:
                return std::make_unique<MSHWriter>();
            case TiGER::IOType::PLS:
                return std::make_unique<PLSWriter>();
            case TiGER::IOType::FACET:
                return std::make_unique<FACETWriter>();
            case TiGER::IOType::NGMESH:
                return std::make_unique<NGMESHWriter>();
            default:
            {
                std::string d, b, e, f;
                bool isExist = TiGER::pathInfo(path, d, b, e, f);

                if (e == "vtk") {
                    return std::make_unique<VTK42Writer>();
                } else if (e == "stl" || e == "STL") {
                    return std::make_unique<STLWriter>();
                } else if (e == "cgns") {
                    return std::make_unique<CGNSWriter>();
                } else if (e == "mphtxt") {
                    return std::make_unique<MPHWriter>();
                } else if (e == "obj") {
                    return std::make_unique<OBJWriter>();
                } else if (e == "ply") {
                    return std::make_unique<PLYWriter>();
                } else if (e == "ngmesh") {
                    return std::make_unique<NGMESHWriter>();
                } else {
                    TiGER_ERROR("Unsupported file format %d.", e.c_str());
                    return nullptr;
                }
            }
        }
    }
};
} // namespace TiGER
