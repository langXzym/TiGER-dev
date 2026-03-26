#pragma once

#include "cgns_common.h"

#include "common/definitions.h"

namespace TiGER {

// DimensionalUnits_t Node 节点维度单位
class Tiger_INTERNAL CGNSUnits {
public:
    static void writeUnits(CGNS_ENUMT(MassUnits_t) mass,
                           CGNS_ENUMT(LengthUnits_t) length,
                           CGNS_ENUMT(TimeUnits_t) time,
                           CGNS_ENUMT(TemperatureUnits_t) temperature,
                           CGNS_ENUMT(AngleUnits_t) angle);

    static void writeUnitsfull(CGNS_ENUMT(MassUnits_t) mass,
                               CGNS_ENUMT(LengthUnits_t) length,
                               CGNS_ENUMT(TimeUnits_t) time,
                               CGNS_ENUMT(TemperatureUnits_t) temperature,
                               CGNS_ENUMT(AngleUnits_t) angle,
                               CGNS_ENUMT(ElectricCurrentUnits_t) current,
                               CGNS_ENUMT(SubstanceAmountUnits_t) amount,
                               CGNS_ENUMT(LuminousIntensityUnits_t) intensity);

    void readNUnits();
    void readUnits();
    void readUnitsfull();

private:
    CG_DECLARE_PROPERTY(std::string, name); // ADF节点名称
    CG_DECLARE_PROPERTY(double, id);        // 节点ADF ID号（地址）
    // CG_DECLARE_PROPERTY(CGNSLink *link); // 链接信息
    // CG_DECLARE_PROPERTY(int, inLink); // 设置是否为链接节点的子节点
    CG_DECLARE_PROPERTY(int, nunits); // 单元数量（5 或 8）
    CG_DECLARE_PROPERTY(CGNS_ENUMT(MassUnits_t), mass);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(LengthUnits_t), length);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(TimeUnits_t), time);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(TemperatureUnits_t), temperature);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(AngleUnits_t), angle);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(ElectricCurrentUnits_t), current);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(SubstanceAmountUnits_t), amount);
    CG_DECLARE_PROPERTY(CGNS_ENUMT(LuminousIntensityUnits_t), intensity);
};
} // namespace TiGER
