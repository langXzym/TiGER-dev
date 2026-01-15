#pragma once
#ifndef _TEST_LOAD_VTK_HPP_
#define _TEST_LOAD_VTK_HPP_
// #include "../tools/meshIO.h"

#include <string>


static std::string load_file(std::string filename)
{
#ifdef _MSC_VER
#ifdef UF
    filename = "Y:/home/CaseLibrary/models/" + filename;
#else
    filename = "Z:/home/sftp1/models/" + filename;
#endif
#else
#ifdef UF
    filename = "/home/CaseLibrary/models/" + filename;
#else
    filename = "/home/sftp1/models/" + filename;
#endif
#endif
    return filename;
}

#endif