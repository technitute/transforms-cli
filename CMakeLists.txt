cmake_minimum_required(VERSION 3.21)

project(
  transforms
  VERSION 0.1.0
  DESCRIPTION "Rigid body transformation CLI"
  LANGUAGES CXX
)

# ── Global settings ───────────────────────────────────────────────────────────
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ── Build options ─────────────────────────────────────────────────────────────
option(TRANSFORMS_BUILD_TESTS "Build test suite" ON)

# ── Developer tools ───────────────────────────────────────────────────────────
include(cmake/ClangTools.cmake)

# ── Dependencies ──────────────────────────────────────────────────────────────
include(cmake/Dependencies.cmake)

# ── Application ───────────────────────────────────────────────────────────────
add_subdirectory(app)

# ── Tests ─────────────────────────────────────────────────────────────────────
if(TRANSFORMS_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
