#pragma once

#include "cgns_base.h"
#include "common/definitions.h"

namespace TiGER {

class Tiger_INTERNAL CGNSFile {
public:
    CGNSFile();
    CGNSFile(const std::string &path, int openMode);
    ~CGNSFile();

    TiGER::CGNSBase &getSpecifiedBase(int id);

    bool isCGNS();
    void open(const std::string &path, int mode);
    void readVersion();
    void readPrecision();
    void getFileType();
    
    void setFileType(int type);
    void close();

    TiGER::CGNSBase &writeBase(const std::string &name);
    TiGER::CGNSBase &writeBase(const std::string &name, int cellDim, int physDim);

    void readNBases();
    void readBases();

private:
    TiGER::CGNSBase &addBase(const std::string &name, int cellDim, int physDim, int B);

private:
    CG_DECLARE_PROPERTY(std::string, path); // 文件名
    CG_DECLARE_PROPERTY(int, type); // 文件类型
    CG_DECLARE_PROPERTY(int, precision); // 文件精度
    CG_DECLARE_PROPERTY(bool, isOpen); // 文件是否打开
    CG_DECLARE_PROPERTY(float, version); // CGNS 文件版本 * 1000
    CG_DECLARE_PROPERTY(int, mode); // 读或写
    CG_DECLARE_PROPERTY(int, fn); // 外部标识符
    CG_DECLARE_PROPERTY(int, nBases); // base 数量

    std::vector<std::unique_ptr<TiGER::CGNSBase>> bases_;
};
} // namespace TiGER
