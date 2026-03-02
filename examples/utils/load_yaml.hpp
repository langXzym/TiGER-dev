#pragma once 

#include "Common/definitions.h"

#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>

#include <memory>
#include <fstream>
#include <iostream>
#include <algorithm>

enum class FieldType {
    AERODYNAMIC,
    TURBOMACHINERY,
    SHIP
};

enum class CurveDiscreteType {
    Normal = 0,
    Dimension,
    DimensionDeltaS,
    Tanh,
    Growth,
    Part,
    Geometric,
    Automatic,
    Shape
};

enum class BoundaryType {
    SYMMETRY,
    PERIODICA,
    PERIODICB,
    WALL,
    FARFIELD
};


template <typename Key, typename Value>
struct KeyValuePair {
    Key key;
    Value value;
};

template <typename Value1, typename Value2>
struct KeyValuePair2 {
    Value1 value1;
    Value2 value2;
};

struct GlobalArgs {
    double hmin;
    double hmax;
    double htheta;
    double hbeta;
};

struct BoundaryLayerArgs {
    unsigned int layerNumber;
    double firstLayerLength;
    double growthRatio;
};

struct PointSource {
    Eigen::Vector3d point;
    double size;
    double growthRatio;
};

struct LineSource {
    Eigen::Vector3d start;
    Eigen::Vector3d end;
    double size;
    double growthRatio;
};


struct EdgeSize {
    int face1;
    int face2;
    double size;
};

struct FaceSize {
    double size;
    std::vector<int> faceid;
};

struct TriangleSource {
    Eigen::Vector3d p0;
    Eigen::Vector3d p1;
    Eigen::Vector3d p2;
    double size;
    double growthRatio;
};

struct CubicSource {
    Eigen::Vector3d p0;
    Eigen::Vector3d p1;
    Eigen::Vector3d p2;
    Eigen::Vector3d p3;
    Eigen::Vector3d p4;
    Eigen::Vector3d p5;
    Eigen::Vector3d p6;
    Eigen::Vector3d p7;
    double size;
    double growthRatio;
};

struct BoundaryInformation {
    BoundaryType type;
    std::string name;
    std::vector<int> ids;
};

struct BoundaryCondition {
    std::vector<BoundaryInformation> boundary;
};

struct BoundaryBox {
    Eigen::Vector3d p0;
    Eigen::Vector3d p1;
};

struct SourceConfig {
    std::vector<PointSource> pointSources;
    std::vector<LineSource> lineSources;
    std::vector<TriangleSource> triangleSources;
    std::vector<CubicSource> cubicSources;
    std::vector<EdgeSize> edgeSizes;
    std::vector<FaceSize> faceSizes;
};

struct AnisoInfo {
    int faceid;
    std::vector<int> wall;
    std::vector<int> match;
};

struct CurveHeight {
    int curveid;
    double height;
};

struct InitHeight {
    int faceid;
    std::vector<CurveHeight> curveHeights;
};

struct ExcessRate {
    int faceid;
    double rate;
};

struct EnergyThrold {
    int faceid;
    double throld;
};

struct CurveDiscrete {
    CurveDiscreteType discreteType;
    int id;
    std::vector<int> ids;
};

struct AnisoConfig {
    std::vector<int> anisoOrder;
    std::vector<AnisoInfo> anisoInfo;
    double defaultInitHeight;
    std::vector<InitHeight> initHeight;
    std::vector<ExcessRate> excessRate;
    std::vector<EnergyThrold> energyThrold;
    double defaultSizing;
    std::vector<CurveDiscrete> specifyCurveDiscrete;
};

struct MeshPeriodicParameter {
    unsigned int bladeNumber;
    double translationDistance;
    Eigen::Vector3d axis;
};

Tiger_API struct InputArgs {
    std::string path;
    
    GlobalArgs global;
    BoundaryLayerArgs blConfig;
    ::BoundaryCondition bcConfig;
    SourceConfig sourceConfig;

    virtual ~InputArgs() = default;
    virtual FieldType GetType() const = 0;
    
    virtual YAML::Node toYAML() const ;
    
    virtual void fromYAML(const YAML::Node& node);
};

Tiger_API struct AeroArgs : public InputArgs {
    AnisoConfig anisoParam;
    FieldType GetType() const override { return FieldType::AERODYNAMIC; }
    
    YAML::Node toYAML() const override;
    
    void fromYAML(const YAML::Node& node) override ;
};

Tiger_API struct TurboArgs : public InputArgs {
    MeshPeriodicParameter periodicParam;
    FieldType GetType() const override { return FieldType::TURBOMACHINERY; }
    
    YAML::Node toYAML() const override ;
    
    void fromYAML(const YAML::Node& node) override;
};

Tiger_API struct ShipArgs : public InputArgs {
    bool halfModel;
    double waterface;
    BoundaryBox bbox;
    FieldType GetType() const override { return FieldType::SHIP; }
    
    YAML::Node toYAML() const override ;
    
    void fromYAML(const YAML::Node& node) override ;
};


// YAML序列化/反序列化函数
Tiger_API void SaveToYAML(const InputArgs& args, const std::string& filename);

Tiger_API std::unique_ptr<InputArgs> LoadFromYAML(const std::string& filename);


std::string toLowerString(FieldType type) ;

std::string toLowerString(BoundaryType type) ;
std::string toLowerString(CurveDiscreteType type) ;

// 反序列化函数 - 从小写字符串转换为枚举
FieldType fromFieldTypeString(const std::string& str) ;

BoundaryType fromBoundaryTypeString(const std::string& str) ;

CurveDiscreteType fromCurveDiscreteTypeString(const std::string& str);

YAML::Node InputArgs::toYAML() const
{
    YAML::Node node;
    node["path"] = path;

    // 全局参数
    node["global"] = global;

    // 边界层参数
    node["blConfig"] = blConfig;

    // 边界条件
    node["bcConfig"] = YAML::Node(YAML::NodeType::Map);
    for (const auto &info : bcConfig.boundary)
    {
        node["bcConfig"]["boundary"].push_back(info);
    }

    // 源配置
    node["sourceConfig"] = YAML::Node(YAML::NodeType::Map);
    for (const auto &ps : sourceConfig.pointSources)
    {
        node["sourceConfig"]["pointSources"].push_back(ps);
    }
    for (const auto &ls : sourceConfig.lineSources)
    {
        node["sourceConfig"]["lineSources"].push_back(ls);
    }
    for (const auto& ts : sourceConfig.triangleSources)
    {
        node["sourceConfig"]["triangleSources"].push_back(ts);
    }
    for (const auto& cs : sourceConfig.cubicSources)
    {
        node["sourceConfig"]["cubicSources"].push_back(cs);
    }
    for (const auto &es : sourceConfig.edgeSizes)
    {
        node["sourceConfig"]["edgeSizes"].push_back(es);
    }
    for (const auto &fs : sourceConfig.faceSizes)
    {
        node["sourceConfig"]["faceSizes"].push_back(fs);
    }

    return node;
}

void InputArgs::fromYAML(const YAML::Node &node)
{
    path = node["path"].as<std::string>();

    // 全局参数
    global = node["global"].as<GlobalArgs>();

    // 边界层参数
    blConfig = node["blConfig"].as<BoundaryLayerArgs>();

    // 边界条件
    bcConfig.boundary.clear();
    for (const auto &bndNode : node["bcConfig"]["boundary"])
    {
        bcConfig.boundary.push_back(bndNode.as<BoundaryInformation>());
    }

    // 源配置
    sourceConfig.pointSources.clear();
    for (const auto &psNode : node["sourceConfig"]["pointSources"])
    {
        sourceConfig.pointSources.push_back(psNode.as<PointSource>());
    }

    sourceConfig.lineSources.clear();
    for (const auto &lsNode : node["sourceConfig"]["lineSources"])
    {
        sourceConfig.lineSources.push_back(lsNode.as<LineSource>());
    }
    sourceConfig.triangleSources.clear();
    for (const auto&tsNode : node["sourceConfig"]["trianglesSources"])
    {
        sourceConfig.triangleSources.push_back(tsNode.as<TriangleSource>());
    }
    sourceConfig.cubicSources.clear();
    for (const auto& csNode : node["sourceConfig"]["cubicSources"])
    {
        sourceConfig.cubicSources.push_back(csNode.as<CubicSource>());
    }

    sourceConfig.edgeSizes.clear();
    for (const auto &esNode : node["sourceConfig"]["edgeSizes"])
    {
        sourceConfig.edgeSizes.push_back(esNode.as<EdgeSize>());
    }

    sourceConfig.faceSizes.clear();
    for (const auto &fsNode : node["sourceConfig"]["faceSizes"])
    {
        sourceConfig.faceSizes.push_back(fsNode.as<FaceSize>());
    }
}

YAML::Node AeroArgs::toYAML() const
{
    YAML::Node node = InputArgs::toYAML();
    node["type"] = toLowerString(GetType());
    node["anisoParam"] = anisoParam;
    return node;
}

void AeroArgs::fromYAML(const YAML::Node &node)
{
    InputArgs::fromYAML(node);
    anisoParam = node["anisoParam"].as<AnisoConfig>();
}

YAML::Node TurboArgs::toYAML() const
{
    YAML::Node node = InputArgs::toYAML();
    node["type"] = toLowerString(GetType());
    node["periodicParam"] = periodicParam;
    return node;
}

void TurboArgs::fromYAML(const YAML::Node &node)
{
    InputArgs::fromYAML(node);
    periodicParam = node["periodicParam"].as<MeshPeriodicParameter>();
}

YAML::Node ShipArgs::toYAML() const
{
    YAML::Node node = InputArgs::toYAML();
    node["type"] = toLowerString(GetType());
    return node;
}

void ShipArgs::fromYAML(const YAML::Node &node)
{
    InputArgs::fromYAML(node);
    halfModel = node["halfModel"].as<bool>();
    waterface = node["waterface"].as<double>();

    bbox = node["bbox"].as<BoundaryBox>();
}

std::string toLowerString(FieldType type)
{
    switch (type)
    {
    case FieldType::AERODYNAMIC:
        return "aerodynamic";
    case FieldType::TURBOMACHINERY:
        return "turbomachinery";
    case FieldType::SHIP:
        return "ship";
    default:
        return "unknown";
    }
}

std::string toLowerString(BoundaryType type)
{
    switch (type)
    {
    case BoundaryType::SYMMETRY:
        return "symmetry";
    case BoundaryType::PERIODICA:
        return "periodica";
    case BoundaryType::PERIODICB:
        return "periodicb";
    case BoundaryType::WALL:
        return "wall";
    case BoundaryType::FARFIELD:
        return "farfield";
    default:
        return "unknown";
    }
}

std::string toLowerString(CurveDiscreteType type)
{
    switch (type)
    {
    case CurveDiscreteType::Normal:
        return "normal";
    case CurveDiscreteType::Dimension:
        return "dimension";
    case CurveDiscreteType::DimensionDeltaS:
        return "dimensiondeltas";
    case CurveDiscreteType::Tanh:
        return "tanh";
    case CurveDiscreteType::Growth:
        return "growth";
    case CurveDiscreteType::Part:
        return "part";
    case CurveDiscreteType::Geometric:
        return "geometric";
    case CurveDiscreteType::Automatic:
        return "automatic";
    case CurveDiscreteType::Shape:
        return "shape";
    default:
        return "unknown";
    }
}

FieldType fromFieldTypeString(const std::string &str)
{
    std::string lowerStr = str;
    std::transform(lowerStr.begin(), lowerStr.end(), lowerStr.begin(), ::tolower);

    if (lowerStr == "aerodynamic")
        return FieldType::AERODYNAMIC;
    if (lowerStr == "turbomachinery")
        return FieldType::TURBOMACHINERY;
    if (lowerStr == "ship")
        return FieldType::SHIP;
    throw std::runtime_error("Unknown field type: " + str);
}

BoundaryType fromBoundaryTypeString(const std::string &str)
{
    std::string lowerStr = str;
    std::transform(lowerStr.begin(), lowerStr.end(), lowerStr.begin(), ::tolower);

    if (lowerStr == "symmetry")
        return BoundaryType::SYMMETRY;
    if (lowerStr == "periodica")
        return BoundaryType::PERIODICA;
    if (lowerStr == "periodicb")
        return BoundaryType::PERIODICB;
    if (lowerStr == "wall")
        return BoundaryType::WALL;
    if (lowerStr == "farfield")
        return BoundaryType::FARFIELD;
    throw std::runtime_error("Unknown boundary type: " + str);
}

CurveDiscreteType fromCurveDiscreteTypeString(const std::string &str)
{
    std::string lowerStr = str;
    std::transform(lowerStr.begin(), lowerStr.end(), lowerStr.begin(), ::tolower);

    if (lowerStr == "normal")
        return CurveDiscreteType::Normal;
    if (lowerStr == "dimension")
        return CurveDiscreteType::Dimension;
    if (lowerStr == "dimensiondeltas")
        return CurveDiscreteType::DimensionDeltaS;
    if (lowerStr == "tanh")
        return CurveDiscreteType::Tanh;
    if (lowerStr == "growth")
        return CurveDiscreteType::Growth;
    if (lowerStr == "part")
        return CurveDiscreteType::Part;
    if (lowerStr == "geometric")
        return CurveDiscreteType::Geometric;
    if (lowerStr == "automatic")
        return CurveDiscreteType::Automatic;
    if (lowerStr == "shape")
        return CurveDiscreteType::Shape;
    throw std::runtime_error("Unknown curve discrete type: " + str);
}

void SaveToYAML(const InputArgs &args, const std::string &filename)
{
    YAML::Node node = args.toYAML();
    std::ofstream fout(filename);
    fout << node;
}

std::unique_ptr<InputArgs> LoadFromYAML(const std::string &filename)
{
    YAML::Node node = YAML::LoadFile(filename);

    if (!node["type"])
    {
        throw std::runtime_error("Missing type field in YAML file");
    }

    FieldType type = fromFieldTypeString(node["type"].as<std::string>());
    std::unique_ptr<InputArgs> ptr;

    switch (type)
    {
    case FieldType::AERODYNAMIC:
        ptr = std::make_unique<AeroArgs>();
        break;
    case FieldType::TURBOMACHINERY:
        ptr = std::make_unique<TurboArgs>();
        break;
    case FieldType::SHIP:
        ptr = std::make_unique<ShipArgs>();
        break;
    default:
        throw std::runtime_error("Unknown field type in YAML file");
    }

    ptr->fromYAML(node);
    return ptr;
}

namespace YAML
{
    template <>
    struct convert<Eigen::Vector3d>
    {
        static Node encode(const Eigen::Vector3d &vec)
        {
            Node node;
            node.SetStyle(EmitterStyle::Flow);
            node.push_back(vec.x());
            node.push_back(vec.y());
            node.push_back(vec.z());
            return node;
        }

        static bool decode(const Node &node, Eigen::Vector3d &vec)
        {
            if (!node.IsSequence() || node.size() != 3)
                return false;
            vec.x() = node[0].as<double>();
            vec.y() = node[1].as<double>();
            vec.z() = node[2].as<double>();
            return true;
        }
    };

    template <>
    struct convert<BoundaryType>
    {
        static Node encode(const BoundaryType &type)
        {
            return Node(toLowerString(type));
        }

        static bool decode(const Node &node, BoundaryType &type)
        {
            try
            {
                type = fromBoundaryTypeString(node.as<std::string>());
                return true;
            }
            catch (...)
            {
                return false;
            }
        }
    };

    template <>
    struct convert<CurveDiscreteType>
    {
        static Node encode(const CurveDiscreteType &type)
        {
            return Node(toLowerString(type));
        }

        static bool decode(const Node &node, CurveDiscreteType &type)
        {
            try
            {
                type = fromCurveDiscreteTypeString(node.as<std::string>());
                return true;
            }
            catch (...)
            {
                return false;
            }
        }
    };

    template <>
    struct convert<GlobalArgs>
    {
        static Node encode(const GlobalArgs &args)
        {
            Node node;
            node["hmin"] = args.hmin;
            node["hmax"] = args.hmax;
            node["htheta"] = args.htheta;
            node["hbeta"] = args.hbeta;
            return node;
        }

        static bool decode(const Node &node, GlobalArgs &args)
        {
            if (!node.IsMap())
                return false;
            args.hmin = node["hmin"].as<double>();
            args.hmax = node["hmax"].as<double>();
            args.htheta = node["htheta"].as<double>();
            args.hbeta = node["hbeta"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<BoundaryLayerArgs>
    {
        static Node encode(const BoundaryLayerArgs &args)
        {
            Node node;
            node["layerNumber"] = args.layerNumber;
            node["firstLayerLength"] = args.firstLayerLength;
            node["growthRatio"] = args.growthRatio;
            return node;
        }

        static bool decode(const Node &node, BoundaryLayerArgs &args)
        {
            if (!node.IsMap())
                return false;
            args.layerNumber = node["layerNumber"].as<unsigned int>();
            args.firstLayerLength = node["firstLayerLength"].as<double>();
            args.growthRatio = node["growthRatio"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<PointSource>
    {
        static Node encode(const PointSource &source)
        {
            Node node;
            node["point"] = source.point;
            node["size"] = source.size;
            node["growthRatio"] = source.growthRatio;
            return node;
        }

        static bool decode(const Node &node, PointSource &source)
        {
            if (!node.IsMap())
                return false;
            source.point = node["point"].as<Eigen::Vector3d>();
            source.size = node["size"].as<double>();
            source.growthRatio = node["growthRatio"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<LineSource>
    {
        static Node encode(const LineSource &source)
        {
            Node node;
            node["start"] = source.start;
            node["end"] = source.end;
            node["size"] = source.size;
            node["growthRatio"] = source.growthRatio;
            return node;
        }

        static bool decode(const Node &node, LineSource &source)
        {
            if (!node.IsMap())
                return false;
            source.start = node["start"].as<Eigen::Vector3d>();
            source.end = node["end"].as<Eigen::Vector3d>();
            source.size = node["size"].as<double>();
            source.growthRatio = node["growthRatio"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<TriangleSource>
    {
        static Node encode(const TriangleSource& source)
        {
            Node node;
            node["p0"] = source.p0;
            node["p1"] = source.p1;
            node["p2"] = source.p2;
            node["size"] = source.size;
            node["growthRatio"] = source.growthRatio;
            return node;
        }

        static bool decode(const Node& node, TriangleSource& source)
        {
            if (!node.IsMap())
                return false;
            source.p0 = node["p0"].as<Eigen::Vector3d>();
            source.p1 = node["p1"].as<Eigen::Vector3d>();
            source.p2 = node["p2"].as<Eigen::Vector3d>();
            source.size = node["size"].as<double>();
            source.growthRatio = node["growthRatio"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<CubicSource>
    {
        static Node encode(const CubicSource& source)
        {
            Node node;
            node["p0"] = source.p0;
            node["p1"] = source.p1;
            node["p2"] = source.p2;
            node["p3"] = source.p3;
            node["p4"] = source.p4;
            node["p5"] = source.p5;
            node["p6"] = source.p6;
            node["p7"] = source.p7;
            node["size"] = source.size;
            node["growthRatio"] = source.growthRatio;
            return node;
        }

        static bool decode(const Node& node, CubicSource& source)
        {
            if (!node.IsMap())
                return false;
            source.p0 = node["p0"].as<Eigen::Vector3d>();
            source.p1 = node["p1"].as<Eigen::Vector3d>();
            source.p2 = node["p2"].as<Eigen::Vector3d>();
            source.p3 = node["p3"].as<Eigen::Vector3d>();
            source.p4 = node["p4"].as<Eigen::Vector3d>();
            source.p5 = node["p5"].as<Eigen::Vector3d>();
            source.p6 = node["p6"].as<Eigen::Vector3d>();
            source.p7 = node["p7"].as<Eigen::Vector3d>();
            source.size = node["size"].as<double>();
            source.growthRatio = node["growthRatio"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<EdgeSize>
    {
        static Node encode(const EdgeSize &edge)
        {
            Node node;
            node["face1"] = edge.face1;
            node["face2"] = edge.face2;
            node["size"] = edge.size;
            return node;
        }

        static bool decode(const Node &node, EdgeSize &edge)
        {
            if (!node.IsMap())
                return false;
            edge.face1 = node["face1"].as<int>();
            edge.face2 = node["face2"].as<int>();
            edge.size = node["size"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<FaceSize>
    {
        static Node encode(const FaceSize &face)
        {
            Node node;
            node["size"] = face.size;
            node["faceid"] = face.faceid;
            return node;
        }

        static bool decode(const Node &node, FaceSize &face)
        {
            if (!node.IsMap())
                return false;
            face.size = node["size"].as<double>();
            face.faceid = node["faceid"].as<std::vector<int>>();
            return true;
        }
    };

    template <>
    struct convert<BoundaryInformation>
    {
        static Node encode(const BoundaryInformation &info)
        {
            Node node;
            node["type"] = info.type;
            node["name"] = info.name;
            node["ids"] = info.ids;
            return node;
        }

        static bool decode(const Node &node, BoundaryInformation &info)
        {
            if (!node.IsMap())
                return false;
            info.type = node["type"].as<BoundaryType>();
            info.name = node["name"].as<std::string>();
            info.ids = node["ids"].as<std::vector<int>>();
            return true;
        }
    };

    template <>
    struct convert<AnisoInfo>
    {
        static Node encode(const AnisoInfo &info)
        {
            Node node;
            node["faceid"] = info.faceid;
            node["wall"] = info.wall;
            node["match"] = info.match;
            return node;
        }

        static bool decode(const Node &node, AnisoInfo &info)
        {
            if (!node.IsMap())
                return false;
            info.faceid = node["faceid"].as<int>();
            info.wall = node["wall"].as<std::vector<int>>();
            info.match = node["match"].as<std::vector<int>>();
            return true;
        }
    };

    template <>
    struct convert<CurveHeight>
    {
        static Node encode(const CurveHeight &ch)
        {
            Node node;
            node["curveid"] = ch.curveid;
            node["height"] = ch.height;
            return node;
        }

        static bool decode(const Node &node, CurveHeight &ch)
        {
            if (!node.IsMap())
                return false;
            ch.curveid = node["curveid"].as<int>();
            ch.height = node["height"].as<double>();
            return true;
        }
    };

    template<>
    struct convert<BoundaryBox> {
        static Node encode(const BoundaryBox& box) {
            Node node;
            node["p0"] = std::vector<double>{ box.p0.x(), box.p0.y(), box.p0.z() };
            node["p1"] = std::vector<double>{ box.p1.x(), box.p1.y(), box.p1.z() };
            return node;
        }

        static bool decode(const Node& node, BoundaryBox& box) {
            if (!node.IsMap() || !node["p0"] || !node["p1"]) {
                return false;
            }

            auto p0 = node["p0"].as<std::vector<double>>();
            auto p1 = node["p1"].as<std::vector<double>>();

            if (p0.size() != 3 || p1.size() != 3) {
                return false;
            }

            box.p0 = Eigen::Vector3d(p0[0], p0[1], p0[2]);
            box.p1 = Eigen::Vector3d(p1[0], p1[1], p1[2]);
            return true;
        }
    }; 

    template <>
    struct convert<InitHeight>
    {
        static Node encode(const InitHeight &ih)
        {
            Node node;
            node["faceid"] = ih.faceid;
            node["curveHeights"] = ih.curveHeights;
            return node;
        }

        static bool decode(const Node &node, InitHeight &ih)
        {
            if (!node.IsMap())
                return false;
            ih.faceid = node["faceid"].as<int>();
            ih.curveHeights = node["curveHeights"].as<std::vector<CurveHeight>>();
            return true;
        }
    };

    template <>
    struct convert<ExcessRate>
    {
        static Node encode(const ExcessRate &er)
        {
            Node node;
            node["faceid"] = er.faceid;
            node["rate"] = er.rate;
            return node;
        }

        static bool decode(const Node &node, ExcessRate &er)
        {
            if (!node.IsMap())
                return false;
            er.faceid = node["faceid"].as<int>();
            er.rate = node["rate"].as<double>();
            return true;
        }
    };

    template <>
    struct convert<EnergyThrold>
    {
        static Node encode(const EnergyThrold &et)
        {
            Node node;
            node["faceid"] = et.faceid;
            node["throld"] = et.throld;
            return node;
        }

        static bool decode(const Node &node, EnergyThrold &et)
        {
            if (!node.IsMap())
                return false;
            et.faceid = node["faceid"].as<int>();
            et.throld = node["throld"].as<double>();
            return true;
        }
    };

    

    template <>
    struct convert<CurveDiscrete>
    {
        static Node encode(const CurveDiscrete &cd)
        {
            Node node;
            node["discreteType"] = cd.discreteType;
            node["pointNum"] = cd.id;
            node["ids"] = cd.ids;
            return node;
        }

        static bool decode(const Node &node, CurveDiscrete &cd)
        {
            if (!node.IsMap())
                return false;
            cd.discreteType = node["discreteType"].as<CurveDiscreteType>();
            cd.id = node["pointNum"].as<int>();
            cd.ids = node["ids"].as<std::vector<int>>();
            return true;
        }
    };

    template <>
    struct convert<AnisoConfig>
    {
        static Node encode(const AnisoConfig &config)
        {
            Node node;
            node["anisoOrder"] = config.anisoOrder;
            node["defaultInitHeight"] = config.defaultInitHeight;
            node["defaultSizing"] = config.defaultSizing;

            node["anisoInfo"] = config.anisoInfo;
            node["initHeight"] = config.initHeight;
            node["excessRate"] = config.excessRate;
            node["energyThrold"] = config.energyThrold;
            node["specifyCurveDiscrete"] = config.specifyCurveDiscrete;

            return node;
        }

        static bool decode(const Node &node, AnisoConfig &config)
        {
            if (!node.IsMap())
                return false;

            config.anisoOrder = node["anisoOrder"].as<std::vector<int>>();
            config.defaultInitHeight = node["defaultInitHeight"].as<double>();
            config.defaultSizing = node["defaultSizing"].as<double>();

            config.anisoInfo = node["anisoInfo"].as<std::vector<AnisoInfo>>();
            config.initHeight = node["initHeight"].as<std::vector<InitHeight>>();
            config.excessRate = node["excessRate"].as<std::vector<ExcessRate>>();
            config.energyThrold = node["energyThrold"].as<std::vector<EnergyThrold>>();
            config.specifyCurveDiscrete = node["specifyCurveDiscrete"].as<std::vector<CurveDiscrete>>();

            return true;
        }
    };

    template <>
    struct convert<MeshPeriodicParameter>
    {
        static Node encode(const MeshPeriodicParameter &param)
        {
            Node node;
            node["bladeNumber"] = param.bladeNumber;
            node["translationDistance"] = param.translationDistance;
            node["axis"] = param.axis;
            return node;
        }

        static bool decode(const Node &node, MeshPeriodicParameter &param)
        {
            if (!node.IsMap())
                return false;
            param.bladeNumber = node["bladeNumber"].as<unsigned int>();
            param.translationDistance = node["translationDistance"].as<double>();
            param.axis = node["axis"].as<Eigen::Vector3d>();
            return true;
        }
    };
}
