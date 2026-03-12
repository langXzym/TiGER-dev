function(configure_surface_mesh_example_target target_name source_path)
    set(EXTERN_DIR ${CMAKE_SOURCE_DIR}/../extern)

    add_executable(${target_name} ${source_path})

    target_include_directories(${target_name} PUBLIC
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
        ${target_name} PRIVATE
        ${EXTERN_DIR}/cgns/lib
        ${EXTERN_DIR}/opencascade/lib
        ${CMAKE_SOURCE_DIR}/../lib/
        ${CMAKE_SOURCE_DIR}/extern/yaml/lib
    )

    if(MSVC)
        file(GLOB LIBRARY_FILES "${EXTERN_DIR}/cgns/*.lib")
        foreach(lib_file ${LIBRARY_FILES})
            get_filename_component(lib_name ${lib_file} NAME_WE)
            target_link_libraries(${target_name} PRIVATE ${lib_name})
        endforeach()

        file(GLOB LIBRARY_FILES "${CMAKE_SOURCE_DIR}/../lib/*.lib")
        foreach(lib_file ${LIBRARY_FILES})
            get_filename_component(lib_name ${lib_file} NAME_WE)
            target_link_libraries(${target_name} PRIVATE ${lib_name})
        endforeach()

        file(GLOB LIBRARY_FILES "${EXTERN_DIR}/opencascade/*.lib")
        foreach(lib_file ${LIBRARY_FILES})
            get_filename_component(lib_name ${lib_file} NAME_WE)
            target_link_libraries(${target_name} PRIVATE ${lib_name})
        endforeach()

        target_link_libraries(${target_name} PRIVATE yaml-cpp Shlwapi)
    endif()
endfunction()