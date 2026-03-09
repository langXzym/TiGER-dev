message("Building endpoint dedup test")
project(base_dedup)

# 源文件（文件需命名为 test_dedup.cpp）
set(SOURCE ${CMAKE_SOURCE_DIR}/src/test_dedup.cpp)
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
