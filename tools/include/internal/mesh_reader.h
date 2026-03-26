#pragma once

#include "mesh.h"

namespace TiGER {
class MeshReader {
public:
    virtual ~MeshReader() = default;
    virtual void read(const std::string &path,
                      TiGER::Mesh &mesh,
                      const TiGER::IOParameters &args) = 0;
    virtual void read(const std::string &path, std::vector<TiGER::Mesh> &mesh) = 0;
    virtual std::string about() = 0;
    double getLastReadTime() const { return lastReadTime_; }

protected:
    double lastReadTime_ = 0.0;
};
} // namespace TiGER
