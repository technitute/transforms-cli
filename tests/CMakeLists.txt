add_executable(transforms_tests transforms_tests.cpp)

target_include_directories(transforms_tests PRIVATE ${CMAKE_SOURCE_DIR}/app)

target_link_libraries(transforms_tests
  PRIVATE
    Eigen3::Eigen
    GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(transforms_tests)
