file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cc")
configure_file(cmake/config.hh.in include/xronos/util/gen/config.hh @ONLY)

file(GLOB_RECURSE HEADERS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hh" "${CMAKE_CURRENT_BINARY_DIR}/include/*.hh")

add_library(xronos-util ${SOURCES})
target_sources(
  xronos-util
  PUBLIC FILE_SET HEADERS
  TYPE HEADERS
  BASE_DIRS $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include> $<INSTALL_INTERFACE:include>
  FILES ${HEADERS}
)
xronos_target_warnings(xronos-util)
set_target_properties(xronos-util PROPERTIES VERIFY_INTERFACE_HEADER_SETS ON)
set_target_properties(xronos-util PROPERTIES VERSION "${PROJECT_VERSION}" SOVERSION 1)

file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test/*.cc")
set(UTIL_TEST_SOURCES ${TEST_SOURCES} PARENT_SCOPE)  # make the variable available in parent CMakeLists.txt
if(XRONOS_LIB_BUILD_TESTS)
  add_executable(xronos-util-tests ${TEST_SOURCES})
  xronos_target_warnings(xronos-util-tests)
  target_link_libraries(
    xronos-util-tests
    PRIVATE xronos-util Catch2::Catch2WithMain
  )
  catch_discover_tests(xronos-util-tests)
endif()

add_library(xronos::xronos-util ALIAS xronos-util)
