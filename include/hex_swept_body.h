#pragma once
#include "tiger.h"
#include "common/definitions.h"


struct SweptConfig
{
	SweptConfig() {}

	SweptConfig(const std::vector<std::vector<int>>& source_face_id, const std::vector<std::vector<int>>& target_face_id, const std::vector<std::vector<int>>& side_face_id)
		:source(source_face_id),
		target(target_face_id),
		side(side_face_id),
		input_filename(""),
		output_filename(""),
		is_run(false),
		is_use_id(true)
	{}

	SweptConfig(const std::vector<std::vector<int>>& source_face_id, const std::vector<std::vector<int>>& target_face_id
		, const std::vector<std::vector<int>>& side_face_id,const std::string& input_file,const std::string output_file,
		const bool& is_run,const bool& is_use_id)
		:source(source_face_id),
		target(target_face_id),
		side(side_face_id),
		input_filename(input_file),
		output_filename(output_filename),
		is_run(is_run),
		is_use_id(is_use_id)
	{}

	bool is_run = false;
	bool is_use_id = false;
	std::string input_filename;
	std::string output_filename;
	std::vector<std::vector<int>> source;
	std::vector<std::vector<int>> target;
	std::vector<std::vector<int>> side;

	void check(int size)
	{
		if (checkSize(source, size) || checkSize(target, size) || checkSize(side, size))
		{
			source.resize(size);
			target.resize(size);
			side.resize(size);
		}
		return;
	}

private:
	bool checkSize(std::vector<std::vector<int>>& vec, const int size)
	{
		if (vec.size() < size)
		{
			return true;
		}
	}
};

// Windows 平台使用 declspec
#if defined(_WIN32) || defined(_WIN64)
#  ifdef TIGER_BUILD_DLL    // 在编译动态库时由 CMake 或构建系统定义
#    define TiGER_API __declspec(dllexport)
#  else
#    define TiGER_API __declspec(dllimport)
#  endif

// 非 Windows 平台（GCC/Clang），使用 visibility 或为空
#else
#  if defined(__GNUC__) && __GNUC__ >= 4
#    define TiGER_API __attribute__ ((visibility ("default")))
#  else
#    define TiGER_API
#  endif
#endif


void generateSweptBodyHexahedronMesh(TiGER::Geometry Geo, SweptConfig& swept_config, TiGER::VolumeMesh& vol_mesh);


