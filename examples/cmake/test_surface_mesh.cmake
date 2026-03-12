message("Building surface mesh test")
project(test_surface_mesh)

include(${CMAKE_CURRENT_LIST_DIR}/surface_mesh_test_common.cmake)

set(SOURCE ${CMAKE_SOURCE_DIR}/src/test_surface_mesh.cpp)
configure_surface_mesh_example_target(${PROJECT_NAME} ${SOURCE})