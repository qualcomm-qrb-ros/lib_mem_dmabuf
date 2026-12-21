cmake_minimum_required(VERSION 3.20)
project(lib_mem_dmabuf VERSION 1.1.3)

# Default to C17
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 17)
  set(CMAKE_C_STANDARD_REQUIRED ON)
endif()

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/dmabuf.cpp
)

set_target_properties(${PROJECT_NAME} PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 1)
target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # Use the same format rules as the repository's clang-format workflow.
  set(ament_cmake_uncrustify_FOUND TRUE)
  find_package(ament_cmake_test REQUIRED)
  find_program(CLANG_FORMAT_EXECUTABLE NAMES clang-format REQUIRED)
  file(GLOB_RECURSE format_sources
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp")
  ament_add_test(clang_format
    COMMAND "${CLANG_FORMAT_EXECUTABLE}" --dry-run --Werror --style=file ${format_sources}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
