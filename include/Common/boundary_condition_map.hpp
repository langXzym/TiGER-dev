#pragma once
/*
@author: yhf
@date: 2024-12-05
*/
#include <array>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace TiGER {

// Enum representing different boundary conditions
enum BoundaryCondition {
    Null = 0,
    UserDefined = 1,
    AxisymmetricWedge = 2,
    DegenerateLine = 3,
    DegeneratePoint = 4,
    Dirichlet = 5,
    Extrapolate = 6,
    Farfield = 7,
    General = 8,
    Inflow = 9,
    InflowSubsonic = 10,
    InflowSupersonic = 11,
    Neumann = 12,
    Outflow = 13,
    OutflowSubsonic = 14,
    OutflowSupersonic = 15,
    SymmetryPlane = 16,
    SymmetryPolar = 17,
    TunnelInflow = 18,
    TunnelOutflow = 19,
    Wall = 20,
    WallInviscid = 21,
    WallViscous = 22,
    WallViscousHeatFlux = 23,
    WallViscousIsothermal = 24,
    FamilySpecified = 25,
    Symmetry = 26,
    AdjacentGrid = 27,
    MatchNoPush = 28,
    Inlet = 29,
    Outlet = 30,
    PeriodicSymmetry = 31,
    Match = 32,
};

// 定义数据获取位置
enum GridLocation {
    Default = 0,
    PointInt,
    CellInt
};

class BoundaryConditionMap {
public:
    // 使用 std::map 存储实体ID与对应的边界条件和字符串的映射
    std::map<int, std::pair<BoundaryCondition, std::string>> entity_to_boundary;

    GridLocation location_;

    std::array<double, 12> per_face; /*周期性面控制矩阵,前9位为旋转矩阵 m00，m01，m02 ....
              ，后三位为位移向量xyz**/

    // Constructor
    BoundaryConditionMap() = default;

    [[nodiscard]] auto location() const -> const GridLocation & { return location_; } 
    auto location(const GridLocation &value) -> decltype(*this) &                   
    {                                                                   
        location_ = value;                                                
        return *this;                                                   
    }                                                                   

    // Add a entity ID and its boundary condition along with the string
    void add_entity_to_boundary(int entity_id, BoundaryCondition bc, const std::string &name = "")
    {
        // Add the entity to the entity-to-boundary map
        entity_to_boundary[entity_id] = {bc, name};
    }

    void add_per_face(size_t index, double value)
    {
        if (index < per_face.size()) {
            per_face[index] = value;
        } else {
            throw std::out_of_range("Index out of range for per_face array.");
        }
    }

    // Iterator for iterating over entity IDs and BoundaryConditions
    typedef std::map<int, std::pair<BoundaryCondition, std::string>>::const_iterator Iterator;

    // Return an iterator to the first element
    Iterator begin() { return Iterator(entity_to_boundary.begin()); }

    // Return an iterator to the end (one past the last element)
    Iterator end() { return Iterator(entity_to_boundary.end()); }

    Iterator begin() const { return Iterator(entity_to_boundary.begin()); }

    // Return an iterator to the end (one past the last element)
    Iterator end() const { return Iterator(entity_to_boundary.end()); }
    const std::size_t &size() const { return entity_to_boundary.size(); }

    // 重载operator[]来支持通过entity_id获取BoundaryCondition
    BoundaryCondition &operator[](int entity_id)
    {
        // 如果entity_id不存在，会插入一个默认值
        return entity_to_boundary[entity_id].first; // 返回对应entity_id的BoundaryCondition
    }

    const BoundaryCondition &operator[](int entity_id) const
    {
        // 返回const版本，防止修改
        return entity_to_boundary.at(entity_id).first;
    }

    // Overload operator[] to return vector<int> based on a string (name)
    std::vector<int> operator[](const std::string &name)
    {
        std::vector<int> entity_ids;
        for (const auto &i : entity_to_boundary) {
            if (i.second.second == name) {
                entity_ids.push_back(i.first);
            }
        }
        return entity_ids;
    }
    // Overload operator[] to return vector<int> based on a string (name)
    const std::vector<int> operator[](const std::string &name) const
    {
        std::vector<int> entity_ids;
        for (const auto &i : entity_to_boundary) {
            if (i.second.second == name) {
                entity_ids.push_back(i.first);
            }
        }
        return entity_ids;
    }

    // Overload operator[] to return vector<int> based on BoundaryCondition
    std::vector<int> operator[](BoundaryCondition bc)
    {
        std::vector<int> entity_ids;
        for (const auto &i : entity_to_boundary) {
            if (i.second.first == bc) {
                entity_ids.push_back(i.first);
            }
        }
        return entity_ids;
    }

    const std::vector<int> operator[](BoundaryCondition bc) const
    {
        std::vector<int> entity_ids;
        for (const auto &i : entity_to_boundary) {
            if (i.second.first == bc) {
                entity_ids.push_back(i.first);
            }
        }
        return entity_ids;
    }

protected:
    Iterator iter;
};

} // namespace TiGER
