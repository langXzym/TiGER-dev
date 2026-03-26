#pragma once

#include "mesh_reader.h"

namespace TiGER {

class NGMESHWriter : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh) override
    {
        TiGER_TIMER_START(NGMESHWriter);
        TiGER_ERROR() << "NGMESH reading is not currently supported" << std::endl;

        

        lastReadTime_ = TiGER_TIMER_END_SEC(NGMESHWriter);
    }

    void read(const std::string &path,
              std::vector<TiGER::Mesh> &meshs) override
    {
        TiGER_TIMER_START(NGMESHWriter);
        TiGER_ERROR() << "Multi-mesh reading for .ngmesh is not currently supported" << std::endl;
     

     
        lastReadTime_ = TiGER_TIMER_END_SEC(NGMESHWriter);
    }

    std::string about() override { return "NGMESHReader"; }

private:


};

} // namespace TiGER