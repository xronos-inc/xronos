cmake_minimum_required(VERSION 3.28)

project(
  ${SKBUILD_PROJECT_NAME}
  LANGUAGES CXX
  VERSION ${SKBUILD_PROJECT_VERSION})

# require C++ 20
set(CMAKE_CXX_STANDARD 20 CACHE STRING "The C++ standard." FORCE)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Colorize compilation output
set(CMAKE_COLOR_DIAGNOSTICS ON)

# Generate compilation database
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# lib declares this option as well, defaulting to off when lib is a
# subproject. Declaring it first gives it this project's default.
option(XRONOS_STRICT_WARNINGS "Enable strict warnings and treat them as errors" ${PROJECT_IS_TOP_LEVEL})

include(FetchContent)
if(${SKBUILD_STATE} STREQUAL "sdist")
  message("Building sdist.")
  file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/../cpp-sdk" DESTINATION "${CMAKE_CURRENT_SOURCE_DIR}/sdist")
  file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/../lib" DESTINATION "${CMAKE_CURRENT_SOURCE_DIR}/sdist")
  file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/../third-party" DESTINATION "${CMAKE_CURRENT_SOURCE_DIR}/sdist")
  return()
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/sdist")
  message("Building from sdist.")
  FetchContent_Declare(
    xronos-sdk
    SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/sdist/cpp-sdk"
  )
else()
  message("Building from source tree.")
  FetchContent_Declare(
    xronos-sdk
    SOURCE_DIR "${PROJECT_SOURCE_DIR}/../cpp-sdk"
    FIND_PACKAGE_ARGS CONFIG
  )
endif()
FetchContent_MakeAvailable(xronos-sdk)
if(NOT COMMAND xronos_target_warnings)
  # The installed SDK package does not include lib's package, which defines
  # xronos_target_warnings.
  find_package(xronos-lib CONFIG REQUIRED)
endif()


find_package(Python 3.11.0...<3.16.0 REQUIRED COMPONENTS Interpreter
  Development.Module)
find_package(pybind11 CONFIG REQUIRED)

python_add_library(_cpp_sdk MODULE "${CMAKE_CURRENT_SOURCE_DIR}/cpp/cpp_sdk.cc" WITH_SOABI)
target_link_libraries(_cpp_sdk PRIVATE xronos::xronos-sdk pybind11::headers)
xronos_target_warnings(_cpp_sdk)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(_cpp_sdk PRIVATE -Wl,--exclude-libs,ALL)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
  target_link_options(_cpp_sdk PRIVATE -Wl,-exported_symbols_list,${CMAKE_CURRENT_LIST_DIR}/exported_symbols.txt)
endif()

target_include_directories(_cpp_sdk PRIVATE "${CMAKE_CURRENT_LIST_DIR}/include")
set_target_properties(_cpp_sdk PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN YES
)

install(TARGETS _cpp_sdk DESTINATION ${SKBUILD_PROJECT_NAME})

add_custom_target(xronos-py-bindings-format
  COMMAND clang-format -i -style=file $<TARGET_PROPERTY:_cpp_sdk,SOURCES>
  COMMAND_EXPAND_LISTS
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
)
add_custom_target(xronos-py-bindings-check-format
  COMMAND clang-format --dry-run --Werror -style=file $<TARGET_PROPERTY:_cpp_sdk,SOURCES>
  COMMAND_EXPAND_LISTS
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
)

add_custom_target(xronos-py-bindings-lint COMMAND
  clang-tidy --quiet -p ${CMAKE_CURRENT_BINARY_DIR} $<TARGET_PROPERTY:_cpp_sdk,SOURCES>
  COMMAND_EXPAND_LISTS
)
