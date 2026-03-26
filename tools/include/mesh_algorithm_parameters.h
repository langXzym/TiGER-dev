#pragma once

#include "common/parameters.h"
#include <unordered_map>

#include <unordered_map>

#define MAP_DECLARE_PROPERTY(TYPE, NAME, ...)                               \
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

class MeshAlgorithmParameters : public APIPara {
public:
    MAP_DECLARE_PROPERTY(bool, reservedAttribute, false); // 属性保留  
    MAP_DECLARE_PROPERTY(bool, detectBsoundaryEdges, false); // 边界边检测  
};
} // namespace TiGER
