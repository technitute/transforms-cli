add_executable(transforms_cli main.cpp)

target_include_directories(transforms_cli PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(transforms_cli
  PRIVATE
    Eigen3::Eigen
    yaml-cpp::yaml-cpp
)
