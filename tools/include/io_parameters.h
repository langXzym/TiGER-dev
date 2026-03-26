#pragma once

#include "common/parameters.h"
#include <unordered_map>

#include <unordered_map>

#define IO_DECLARE_PROPERTY(TYPE, NAME, ...)                            \
public:                                                                 \
    [[nodiscard]] auto NAME() const -> const TYPE & { return NAME##_; } \
    auto NAME(TYPE value) -> decltype(*this) &                          \
    {                                                                   \
        NAME##_ = value;                                                \
        return *this;                                                   \
    }                                                                   \
                                                                        \
protected:                                                              \
    TYPE NAME##_ { __VA_ARGS__ }

namespace TiGER {

enum class IOType {
    Default,
    VTK4_2,
    VTK5_1,
    STL,
    CGNS,
    MPHTXT,
    OBJ,
    PLY,
    MSH,
    PLS,
    FACET,
    NGMESH
};

enum class IOFormat {
    Default,
    BINARY, // vtk, stl, obj, stl
    ASCII,  // vtk, stl, obj, stl, mph, ngmesh
    ADF,    // cgns
    HDF5,   // cgns
    ADF2    // cgns
};

class IOParameters : public APIPara {
public:

    // 通用参数设置
    IO_DECLARE_PROPERTY(IOType, type, IOType::Default);       // 文件类型
    IO_DECLARE_PROPERTY(IOFormat, format, IOFormat::Default); // 文件格式
    
    // 写入参数设置 
    IO_DECLARE_PROPERTY(bool,
                        enableCGNSWriteMixed,
                        true); // 是否启用写入CGNS时section写入方式均为MIXED
    IO_DECLARE_PROPERTY(bool,
                        enableWriteCGNSAsSingleZone,
                        false); // 是否启用写入多个CGNS时写入单个Zone，写入时需要提供name
    IO_DECLARE_PROPERTY(bool, enableRealDouble, true); // 是否启用写入时是否为双精度
    IO_DECLARE_PROPERTY(bool, enableWriteCGNSAsBoco,
                        true);                         // 是否启用写入边界条件
    IO_DECLARE_PROPERTY(bool, enableWriteVolumeFirst,
                        false);                         // 写入时优先写入体网格
    
    // 读取参数设置
    IO_DECLARE_PROPERTY(bool, readBocoBySection,
                        false); // 是否启用读取边界条件时按Section读取
};

using ExtraInformatrion = std::unordered_map<std::string, std::vector<std::vector<int>>>;

} // namespace TiGER
