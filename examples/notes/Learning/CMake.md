我先看一下 examples 里现有目标是怎么接进 CMake 的，然后按你这个新测试文件的情况，给你一套最小改动的接入方式。

读取 [](file:///d%3A/integration/examples/cmake)

读取 [](file:///d%3A/integration/examples/CMakeLists.txt)

读取 [](file:///d%3A/integration/examples/cmake/test_surface_mesh_api.cmake)

读取 [](file:///d%3A/integration/examples/cmake/test_dedup.cmake)

你这个新文件 test_surface_mesh.cpp 现在只是“源码存在”，但还没有接进 CMake，所以目前还不能直接编译成一个新 exe。现有 examples 工程只会 include 这几个目标定义文件，见 CMakeLists.txt。也就是说，你得先给这个新测试补一个对应的 cmake 目标。

**最小接入方式**

现有工程的模式很固定，你直接照着 test_surface_mesh_api.cmake 或 test_dedup.cmake 新建一个同类文件最省事。建议新建一个：
examples/cmake/test_surface_mesh.cmake

内容可以按这个模板写：

```cmake
message("Building surface mesh test")
project(surface_mesh)

set(SOURCE ${CMAKE_SOURCE_DIR}/src/test_surface_mesh.cpp)
add_executable(${PROJECT_NAME} ${SOURCE})

set(EXTERN_DIR ${CMAKE_SOURCE_DIR}/../extern)
target_include_directories(${PROJECT_NAME} PUBLIC
    ${CMAKE_SOURCE_DIR}/../include
    ${EXTERN_DIR}/geom
    ${EXTERN_DIR}/cli11
    ${CMAKE_SOURCE_DIR}/extern/catch2
    ${EXTERN_DIR}/eigen
    ${EXTERN_DIR}/libigl/include
    ${CMAKE_SOURCE_DIR}/../tools/include
    ${CMAKE_SOURCE_DIR}/extern/yaml/include
    ${EXTERN_DIR}/cgns/include
    ${CMAKE_SOURCE_DIR}/utils
)

target_link_directories(
    ${PROJECT_NAME} PRIVATE
    ${EXTERN_DIR}/cgns/lib
    ${EXTERN_DIR}/opencascade/lib
    ${CMAKE_SOURCE_DIR}/../lib/
    ${CMAKE_SOURCE_DIR}/extern/yaml/lib
)

if(MSVC)
    file(GLOB LIBRARY_FILES "${EXTERN_DIR}/cgns/*.lib")
    foreach(lib_file ${LIBRARY_FILES})
        get_filename_component(lib_name ${lib_file} NAME_WE)
        target_link_libraries(${PROJECT_NAME} PRIVATE ${lib_name})
    endforeach()

    file(GLOB LIBRARY_FILES "${CMAKE_SOURCE_DIR}/../lib/*.lib")
    foreach(lib_file ${LIBRARY_FILES})
        get_filename_component(lib_name ${lib_file} NAME_WE)
        target_link_libraries(${PROJECT_NAME} PRIVATE ${lib_name})
    endforeach()

    file(GLOB LIBRARY_FILES "${EXTERN_DIR}/opencascade/*.lib")
    foreach(lib_file ${LIBRARY_FILES})
        get_filename_component(lib_name ${lib_file} NAME_WE)
        target_link_libraries(${PROJECT_NAME} PRIVATE ${lib_name})
    endforeach()

    target_link_libraries(${PROJECT_NAME} PRIVATE yaml-cpp Shlwapi)
endif()
```

然后在 CMakeLists.txt 末尾再加一行：

```cmake
include(${CMAKE_SOURCE_DIR}/cmake/test_surface_mesh.cmake)
```

**配置和编译怎么跑**

第一次把这个新目标接进 CMake 后，需要重新 configure 一次，因为生成系统里多了一个 target：

```powershell
cmake -S D:\integration\examples -B D:\integration\examples\build -G "Visual Studio 17 2022" -A x64
```

然后编译这个新目标：

```powershell
cmake --build D:\integration\examples\build --config Release --target surface_mesh
```

如果你想编译 Debug：

```powershell
cmake --build D:\integration\examples\build --config Debug --target surface_mesh
```

编译完运行：

```powershell
D:\integration\examples\build\Release\surface_mesh.exe --reporter console -s
```

只跑你这个测试文件里的标签 `[test0]`：

```powershell
D:\integration\examples\build\Release\surface_mesh.exe --reporter console -s "[test0]"
```

**后续什么时候还要重新 configure**

接入完成后，后面如果你只是改 test_surface_mesh.cpp 里的实现，就不用再跑 configure 了，直接 build 就行。只有这几类变化才需要重新 configure：

1. 改了 CMakeLists.txt
2. 改了 `examples/cmake/*.cmake`
3. 新增/删除源文件，导致 target 列表变化
4. 改了生成器、平台、工具链

**你这个文件当前有一个运行时坑**

你在 test_surface_mesh.cpp 里写的是：

```cpp
std::string model_path = "models/CAD_TestSet/D_plane/D_plane.stp";
```

如果你按现在这套任务和调试配置运行，工作目录通常是 build，那这个相对路径大概率找不到文件。更稳的做法是改成和现有测试一样，做多候选路径查找，例如：

```cpp
const std::string model_path = find_first_existing_path({
    "../models/CAD_TestSet/D_plane/D_plane.stp",
    "../../models/CAD_TestSet/D_plane/D_plane.stp"
});
```

不然你很可能会遇到“能编过，但运行时读不到模型”的问题。

**如果你还想接进 VS Code 一键任务**

你现在已经有 surface_mesh_api 和 base_dedup 的任务模板了，所以新目标再补三项就够：

1. `surface_mesh: build Release`
2. `surface_mesh: run Release`
3. `surface_mesh: build and run`

如果要 F5 调试，再加一个 launch 配置，`program` 指向 `examples/build/Release/surface_mesh.exe`，`preLaunchTask` 指向 `surface_mesh: build Release`。

**建议你这样做**

1. 先把新 target 接进 CMake，名字建议就叫 `surface_mesh`
2. 重新跑一次 configure
3. 用 `cmake --build ... --target surface_mesh` 验证能出 exe
4. 再处理你这个测试里的模型路径
5. 最后再把它接进 VS Code 任务和 F5

如果你要，我下一步可以直接按你现有工程风格，给你列出“应该改哪几行”的精确清单：
1. CMakeLists.txt
2. 新的 `test_surface_mesh.cmake` 应该写什么
3. tasks.json 和 launch.json 该怎么补这个新目标