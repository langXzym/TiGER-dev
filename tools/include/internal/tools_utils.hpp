#pragma once

#include <algorithm>
#include <cstdint>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace TiGER {

static std::string trim(const std::string &s)
{
    auto result = s;
    result.erase(0, result.find_first_not_of(" \t\n\r"));
    result.erase(result.find_last_not_of(" \t\n\r") + 1);
    return result;
}

static std::string toUpper(const std::string &s)
{
    std::string result = s;
    std::transform(result.begin(), result.end(), result.begin(), ::toupper);
    return result;
}

static std::string toLower(const std::string &s)
{
    std::string result = s;
    std::transform(result.begin(), result.end(), result.begin(), ::tolower);
    return result;
}

template <typename T>
static std::string toString(const std::vector<T> &d)
{
    std::ostringstream oss;
    for (size_t i = 0; i < d.size(); ++i) {
        oss << d[i] << " \n"[i == d.size() - 1];
    }
    return oss.str();
}

template <typename T = std::string>
static std::vector<T> splitString(const std::string &s)
{
    std::vector<T> tokens;
    std::istringstream iss(s);
    T token;
    while (iss >> token) {
        tokens.push_back(token);
    }
    return tokens;
}

static uint32_t htonl(uint32_t value)
{
    return ((value & 0xFF) << 24) | ((value & 0xFF00) << 8) | ((value >> 8) & 0xFF00) |
           ((value >> 24) & 0xFF);
}

static int bitwiseClzll(uint64_t x)
{
    if (x == 0) {
        return 64;
    }

    // 通过位操作传播最高有效位到所有低位
    x |= (x >> 1);
    x |= (x >> 2);
    x |= (x >> 4);
    x |= (x >> 8);
    x |= (x >> 16);
    x |= (x >> 32);

    // 计算设置位的总数
    x -= (x >> 1) & 0x5555555555555555ULL;
    x = (x & 0x3333333333333333ULL) + ((x >> 2) & 0x3333333333333333ULL);
    x = (x + (x >> 4)) & 0x0F0F0F0F0F0F0F0FULL;
    x += x >> 8;
    x += x >> 16;
    x += x >> 32;

    return 63 - (x & 0x7F);
}

} // namespace TiGER
