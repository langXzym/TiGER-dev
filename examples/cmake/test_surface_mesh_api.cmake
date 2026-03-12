message("Building surface mesh API test")
project(surface_mesh_api)

include(${CMAKE_CURRENT_LIST_DIR}/surface_mesh_test_common.cmake)

set(SOURCE ${CMAKE_SOURCE_DIR}/src/test_surface_mesh_api.cpp)
configure_surface_mesh_example_target(${PROJECT_NAME} ${SOURCE})
