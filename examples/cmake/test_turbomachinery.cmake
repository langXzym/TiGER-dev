message("Building turbomachinery example for Tiger 1.5")
project(turbomachinery)

# 配置需要的源码文件
set(SOURCE ${CMAKE_SOURCE_DIR}/src/demo_samples/test_turbomachinery.cpp)

# 配置可执行文件
add_executable(${PROJECT_NAME} ${SOURCE})

# 设置头文件路径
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
    ${CMAKE_SOURCE_DIR}/utils/demo_utils
)

target_link_directories(
    ${PROJECT_NAME} PRIVATE
    ${EXTERN_DIR}/cgns/lib
    ${EXTERN_DIR}/opencascade/lib
    ${CMAKE_SOURCE_DIR}/../lib/
    ${CMAKE_SOURCE_DIR}/extern/yaml/lib
)

if(MSVC)

    # cgns
    file(GLOB LIBRARY_FILES "${EXTERN_DIR}/cgns/*.lib")
    foreach(lib_file ${LIBRARY_FILES})
        get_filename_component(lib_name ${lib_file} NAME_WE)
        # turbomachinery
        target_link_libraries(turbomachinery PRIVATE ${lib_name})
    endforeach()
    target_link_libraries(${PROJECT_NAME} PRIVATE Shlwapi)

    # TiGER
    file(GLOB LIBRARY_FILES "${CMAKE_SOURCE_DIR}/../lib/*.lib")
    foreach(lib_file ${LIBRARY_FILES})
        get_filename_component(lib_name ${lib_file} NAME_WE)
        # turbomachinery
        target_link_libraries(turbomachinery PRIVATE ${lib_name})
    endforeach()


    # opencascade
    file(GLOB LIBRARY_FILES "${EXTERN_DIR}/opencascade/*.lib")
    foreach(lib_file ${LIBRARY_FILES})
        get_filename_component(lib_name ${lib_file} NAME_WE)
        # turbomachinery
        target_link_libraries(turbomachinery PRIVATE ${lib_name})
    endforeach()

    # yaml
    target_link_libraries(${PROJECT_NAME} PRIVATE yaml-cpp)

endif()
