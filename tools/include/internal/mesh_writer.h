#pragma once

#include "io_parameters.h"
#include "mesh.h"

namespace TiGER {
class MeshWriter {
public:
    virtual ~MeshWriter() = default;
    virtual bool write(const std::string &path,
                       const TiGER::Mesh &mesh,
                       const TiGER::IOParameters &args) = 0;
    virtual bool write(const std::string &path,
                       const std::vector<TiGER::Mesh> &mesh,
                       const TiGER::IOParameters &args) = 0;
    virtual std::string about() = 0;
    double getLastWriteTime() const { return lastWriteTime_; }

protected:
    // virtual void parseParameters(const TiGER::IOParameters &args) = 0;
    double lastWriteTime_ = 0.0;
};
} // namespace TiGER
