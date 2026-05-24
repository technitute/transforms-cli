option(TRANSFORMS_ENABLE_CLANG_TIDY "Run clang-tidy during compilation" OFF)

# ── clang-tidy ────────────────────────────────────────────────────────────────
if(TRANSFORMS_ENABLE_CLANG_TIDY)
  find_program(CLANG_TIDY_EXE NAMES clang-tidy REQUIRED)
  message(STATUS "clang-tidy enabled: ${CLANG_TIDY_EXE}")
  set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY_EXE}")
endif()

# ── clang-format target ───────────────────────────────────────────────────────
find_program(CLANG_FORMAT_EXE NAMES clang-format)
if(CLANG_FORMAT_EXE)
  message(STATUS "clang-format available: ${CLANG_FORMAT_EXE}")

  file(GLOB_RECURSE ALL_SOURCE_FILES
    "${CMAKE_SOURCE_DIR}/transforms/include/*.hpp"
    "${CMAKE_SOURCE_DIR}/transforms/src/*.cpp"
    "${CMAKE_SOURCE_DIR}/app/*.hpp"
    "${CMAKE_SOURCE_DIR}/app/*.cpp"
    "${CMAKE_SOURCE_DIR}/tests/*.hpp"
    "${CMAKE_SOURCE_DIR}/tests/*.cpp"
  )

  add_custom_target(format
    COMMAND ${CLANG_FORMAT_EXE} -i --style=file ${ALL_SOURCE_FILES}
    COMMENT "Running clang-format on all sources"
    VERBATIM
  )

  add_custom_target(format-check
    COMMAND ${CLANG_FORMAT_EXE} --dry-run --Werror --style=file ${ALL_SOURCE_FILES}
    COMMENT "Checking clang-format compliance (no changes written)"
    VERBATIM
  )
else()
  message(STATUS "clang-format not found — 'format' target unavailable")
endif()
