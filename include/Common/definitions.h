#pragma once

#include "./alias.h"
#include <array>
#include <map>
#include <string>
#include <vector>

#if defined(_WIN32) || defined(_WIN64)
#ifdef Tiger_EXPORTS
#define Tiger_API __declspec(dllexport)
#else
#define Tiger_API __declspec(dllimport)
#endif
#define Tiger_INTERNAL
#else
#ifdef Tiger_EXPORTS
#define Tiger_API      __attribute__((visibility("default")))
#define Tiger_INTERNAL __attribute__((visibility("hidden")))
#else
#define Tiger_API
#define Tiger_INTERNAL
#endif
#endif

namespace TiGER {}
