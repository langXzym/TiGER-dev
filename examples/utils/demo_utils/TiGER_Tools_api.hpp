#pragma once

#include "tools.h"
#include <iostream>

static auto loadTestFile(const std::string &fileName) -> std::string
{
    std::string filePath;
    filePath = "Y:/home/CaseLibrary/models/test_tools/" + fileName;
    return filePath;
}

static bool isValidFilePath(const std::string& path) {
    // 检查是否为空
    if (path.empty()) {
        std::cerr << "error: path is empty" << std::endl;
        return false;
    }
    
    // 检查是否只包含空白字符
    if (std::all_of(path.begin(), path.end(), [](char c) { 
        return std::isspace(static_cast<unsigned char>(c)); 
    })) {
        std::cerr << "error: path have only space" << std::endl;
        return false;
    }
    
    // 检查无效字符
    for (char c : path) {
        if (static_cast<unsigned char>(c) < 32) {
            std::cerr << "error: path have control character" << std::endl;
            return false;
        }
    }
    
    return true;
}

static auto getBaseName(const std::string& fileName) -> std::string 
{
    if (!isValidFilePath(fileName)) {
        return "";
    }
    
    // 获取文件名（不带路径）
    std::string baseName;
    auto last_sep = fileName.find_last_of("/\\");
    if (last_sep == std::string::npos) {
        baseName = fileName;
    } else {
        // 处理路径以分隔符结尾的情况
        if (last_sep == fileName.length() - 1) {
            std::cerr << "error: no file name: " << fileName << std::endl;
            return "";
        }
        baseName = fileName.substr(last_sep + 1);
    }
    
    // 检查文件名是否有效
    if (baseName.empty()) {
        std::cerr << "error: extract file is empty: " << fileName << std::endl;
        return "";
    }
    
    // 特殊文件名处理（如 "." 和 ".."）
    if (baseName == "." || baseName == "..") {
        return baseName;
    }
    
    // 获取文件basename（不带后缀）
    auto last_dot = baseName.find_last_of('.');
    if (last_dot == 0) {
        // 点开头的文件名（如 .gitignore）
        if (baseName.find_first_not_of('.', 1) == std::string::npos) {
            // 全点号的文件名（如 "..."）
            return baseName;
        }
        return baseName.substr(0, last_dot);
    } else if (last_dot != std::string::npos && last_dot < baseName.length() - 1) {
        // 正常去除后缀
        return baseName.substr(0, last_dot);
    }
    
    // 没有后缀的文件名
    return baseName;
}

// get file path
static std::string getPath(const std::string& file)  {

}

template <typename T, std::size_t N>
static auto convertToArrVec(const std::vector<std::array<T, N>> &input)
    -> std::vector<std::vector<T>>
{
    std::vector<std::vector<T>> result;
    result.reserve(input.size());

    for (const auto &arr : input) {
        result.emplace_back(arr.begin(), arr.end());
    }

    return result;
}

template <typename T, std::size_t N>
static auto convertToVecArr(const std::vector<std::vector<T>> &input)
    -> std::vector<std::array<T, N>>
{
    std::vector<std::array<T, N>> result;
    result.reserve(input.size());

    for (const auto &vec : input) {
        if (vec.size() != N) {
            throw std::invalid_argument("Inner vector size must be exactly " + std::to_string(N));
        }

        std::array<T, N> arr;
        std::copy_n(vec.begin(), N, arr.begin());
        result.push_back(arr);
    }

    return result;
}
