message("Building surface mesh test")
project(test_surface_mesh)

include(${CMAKE_CURRENT_LIST_DIR}/surface_mesh_test_common.cmake)

set(SOURCE
	${CMAKE_SOURCE_DIR}/src/test_surface_mesh.cpp
	${CMAKE_SOURCE_DIR}/utils/surface_mesh_api.hpp
	${CMAKE_SOURCE_DIR}/utils/surface_mesh_utils.hpp
	${CMAKE_SOURCE_DIR}/utils/endpoint_dedup.hpp
	${CMAKE_SOURCE_DIR}/utils/endpoint_loop_detect.hpp
)
configure_surface_mesh_example_target(${PROJECT_NAME} ${SOURCE})