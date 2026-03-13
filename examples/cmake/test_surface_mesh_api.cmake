message("Building surface mesh API test")
project(surface_mesh_api)

include(${CMAKE_CURRENT_LIST_DIR}/surface_mesh_test_common.cmake)

set(SOURCE
	${CMAKE_SOURCE_DIR}/src/test_surface_mesh_api.cpp
	${CMAKE_SOURCE_DIR}/utils/surface_mesh_api.hpp
	${CMAKE_SOURCE_DIR}/utils/surface_mesh_utils.hpp
)
configure_surface_mesh_example_target(${PROJECT_NAME} ${SOURCE})
