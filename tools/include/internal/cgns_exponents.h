#pragma once

#include "cgns_common.h"
#include "common/definitions.h"

namespace TiGER {

// DimensionalExponents_t Node 节点维度指数
class Tiger_INTERNAL CGNSExponents {
public:
    static void writeExponents(CGNS_ENUMT(DataType_t) type, const std::vector<double> &exponents);
    static void writeExpfull(CGNS_ENUMT(DataType_t) type, const std::vector<double> &exponents);

    void readNExponents();
    void readExponentsInfo();
    void readExponents();
    void readExpfull();

private:
    CG_DECLARE_PROPERTY(std::string, name); // ADF节点名称
    CG_DECLARE_PROPERTY(double, id);        // 节点ADF ID号（地址）
    // CG_DECLARE_PROPERTY(CGNSLink *link); // 链接信息
    // CG_DECLARE_PROPERTY(int, inLink);    // 设置是否为链接节点的子节点
    CG_DECLARE_PROPERTY(CGNS_ENUMT(DataType_t), type); // 数据类型
    CG_DECLARE_PROPERTY(std::vector<double>, exponents);
    // MassExponent, LengthExponent, TimeExponent, TemperatureExponent, AngleExponent
    // ElecCurrentExponent, MoleExponent, LumIntensityExponent

    CG_DECLARE_PROPERTY(int, nexps); // 写入的指数数量
};
} // namespace TiGER
