// #ifdef ENABLE_TIGER_LICENSE_CHECK
#pragma once

#include "common/definitions.h"

#include <string>
#include <vector>
// 机器码

namespace TiGER {

class Tiger_API MachineIdentifier {
public:
    // 获取综合机器指纹（推荐使用）
    static std::string getMachineFingerprint();

    // 获取特定类型的机器标识
    static std::string getCPUID();
    static std::string getMACAddress();
    static std::string getHardDiskSerial();
    static std::string getBIOSInfo();
    static std::string getSystemUUID();

private:
    // 平台特定实现
#ifdef _WIN32
    static std::string getWindowsCPUID();
    static std::string getWindowsMACAddress();
    static std::string getWindowsDiskSerial();
    static std::string getWindowsBIOSInfo();
    static std::string getWindowsSystemUUID();
#else
    static std::string getUnixCPUID();
    static std::string getUnixMACAddress();
    static std::string getUnixDiskSerial();
    static std::string getUnixBIOSInfo();
    static std::string getUnixSystemUUID();

// Linux特定
#if defined(__linux__) || defined(__centos__)
    static std::string getLinuxMachineID();
    static std::string getLinuxDMISystemUUID();
    static std::string readFileContent(const std::string &filename);
#endif

// macOS特定
#ifdef __APPLE__
    static std::string getMacSystemProfilerInfo(const std::string &dataType);
    static std::string getMacIOKitInfo(const char *key);
#endif

    // 通用Unix工具函数
    static std::string executeCommand(const std::string &command);
    static std::string trim(const std::string &str);
#endif

    // 通用工具函数
    static std::string hashString(const std::string &input);
    static std::string cleanIdentifier(const std::string &id);
};
} // namespace TiGER

// #endif
