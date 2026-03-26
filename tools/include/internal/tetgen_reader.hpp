#pragma once

#include "mesh_reader.h"

#include "common/exception.hpp"
#include "tools_utils.hpp"

#include <ghc/filesystem.hpp>

#define TETGEN_CHECK_OPERATION(OP, TYPE, MSG)               \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

// 依据 https://wias-berlin.de/software/tetgen/fformats.node.html
class TetgenReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh) 
    {
        
    }

    std::string about() { return "TetgenReader."; }
};
} // namespace TiGER
