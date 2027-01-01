cmake_minimum_required(VERSION 3.10.2)
# C++ only: without the list CMake also looks for a C compiler, in this
# build and in a project that adds the library
project(graph VERSION 4.0.0 LANGUAGES CXX)

## True when this is the project being built, false when another project
## adds it with add_subdirectory. Settings that reach beyond the library are
## made only in the first case: the build type, BUILD_TESTING, the samples
## and packaging belong to the project that is being built.
if (CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(GRAPH_IS_TOP_LEVEL ON)
else ()
  set(GRAPH_IS_TOP_LEVEL OFF)
endif ()

## Project Options
## A project that adds the library with add_subdirectory installs its own
## files only. It sets GRAPH_INSTALL to ON before that line if it installs an
## export set with a target that links the library, which needs the library's
## target in an export set too. option() is passed over when the name is set already: this
## file states a CMake older than policy CMP0077, under which option() would
## discard a value the project set with set().
if (NOT DEFINED GRAPH_INSTALL)
  option(GRAPH_INSTALL "Install the library's headers and package files"
      ${GRAPH_IS_TOP_LEVEL})
endif ()

## The options and settings of the library's own build: its samples, its
## tests and the checks run on them. Their names have no prefix, so a project
## that adds the library never gets them in its cache.
if (GRAPH_IS_TOP_LEVEL)
  option(BUILD_TESTING "Build tests" OFF)
  option(BUILD_SAMPLES "Build samples" ON)
  option(STATIC_CHECK "Perform static check" OFF)
  option(COVERAGE_CHECK "Perform coverage check" OFF)
  option(ENABLE_ASAN "Enable AddressSanitizer" OFF)
  option(ENABLE_UBSAN "Enable UndefinedBehaviorSanitizer" OFF)
  option(ENABLE_TSAN "Enable ThreadSanitizer" OFF)

  # sanity check of the options
  if (COVERAGE_CHECK)
    set(BUILD_TESTING ON)
  endif ()

  ## generate symbols for IDE indexer
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

  if (STATIC_CHECK)
    find_program(CPPCHECK cppcheck)
    if (CPPCHECK)
      message(STATUS "Found cppcheck")
      set(CMAKE_CXX_CPPCHECK cppcheck;--std=c++11;--enable=all)
    endif ()
  endif ()

  if (COVERAGE_CHECK)
    find_program(GCOV gcov)
    if (GCOV)
      message(STATUS "Found gcov")
      set(CMAKE_BUILD_TYPE Debug)
      set(CMAKE_CXX_FLAGS "-g -O0 -Wall -fprofile-arcs -ftest-coverage -fprofile-update=atomic")
    endif ()
  endif ()

  # Sanitizer configuration
  # Note: ASAN and TSAN are mutually exclusive
  # The link option goes into the linker-flag variables: add_link_options
  # needs CMake 3.13, and this file states 3.10.2.
  macro(graph_add_sanitizer_link_option option)
    foreach (kind EXE SHARED MODULE)
      set(CMAKE_${kind}_LINKER_FLAGS "${CMAKE_${kind}_LINKER_FLAGS} ${option}")
    endforeach ()
  endmacro()
  if (ENABLE_ASAN AND ENABLE_TSAN)
    message(FATAL_ERROR "ASAN and TSAN cannot be enabled simultaneously")
  endif ()

  if (ENABLE_ASAN)
    message(STATUS "AddressSanitizer enabled")
    add_compile_options(-fsanitize=address -fno-omit-frame-pointer -g)
    graph_add_sanitizer_link_option(-fsanitize=address)
  endif ()

  if (ENABLE_UBSAN)
    message(STATUS "UndefinedBehaviorSanitizer enabled")
    add_compile_options(-fsanitize=undefined -fno-omit-frame-pointer -g)
    graph_add_sanitizer_link_option(-fsanitize=undefined)
  endif ()

  if (ENABLE_TSAN)
    message(STATUS "ThreadSanitizer enabled")
    add_compile_options(-fsanitize=thread -fno-omit-frame-pointer -g)
    graph_add_sanitizer_link_option(-fsanitize=thread)
  endif ()
endif ()

## Additional cmake module path
set(USER_CMAKE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
list(APPEND CMAKE_MODULE_PATH "${USER_CMAKE_PATH}/modules")
list(APPEND CMAKE_PREFIX_PATH "/usr/lib/${CMAKE_SYSTEM_PROCESSOR}-linux-gnu/cmake")

## Set compiler to use c++ 11 features
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## Choose build type
set(default_build_type "Release")
if (GRAPH_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  message(STATUS "Setting build type to '${default_build_type}' as none was specified.")
  set(CMAKE_BUILD_TYPE "${default_build_type}" CACHE
      STRING "Choose the type of build." FORCE)
  # Set the possible values of build type for cmake-gui
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
      "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif ()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

## Use GNUInstallDirs to install libraries into correct locations on all platforms.
include(GNUInstallDirs)

## Put all binary files into /bin and libraries into /lib
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR})
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/${CMAKE_INSTALL_BINDIR})

## Build library
# Add libraries
add_library(graph INTERFACE)
# The name an installed package gives the target, so that a project links the
# same name whether it adds this directory or finds the package
add_library(xmotion::graph ALIAS graph)
target_include_directories(graph INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

if (GRAPH_IS_TOP_LEVEL AND BUILD_SAMPLES)
  add_subdirectory(sample)
endif ()

# Shared_ptr support validation completed - tests integrated into main test suite

# Build tests
if (GRAPH_IS_TOP_LEVEL AND BUILD_TESTING)
  # The library, its samples and its install need the version this file
  # states. The tests need more, for GoogleTest.
  if (CMAKE_VERSION VERSION_LESS 3.16)
    message(FATAL_ERROR "The tests need CMake 3.16 or later, which "
        "GoogleTest requires. This is CMake ${CMAKE_VERSION}. The library "
        "builds and installs without them: leave BUILD_TESTING off.")
  endif ()
  message(STATUS "Tests will be built")
  enable_testing()
  include(GoogleTest)
  set(BUILD_TESTS ON)
  add_subdirectory(tests)
else ()
  message(STATUS "Tests will not be built")
endif ()

if (GRAPH_INSTALL)
  # Show installation path
  message(STATUS "Project will be installed to ${CMAKE_INSTALL_PREFIX} with 'make install'")

  # targets to install
  install(TARGETS graph
      EXPORT graphTargets
      LIBRARY DESTINATION lib
      ARCHIVE DESTINATION lib
      RUNTIME DESTINATION bin
      INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

  install(DIRECTORY include/graph
      DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

  # export target configuration 
  include(CMakePackageConfigHelpers)
  write_basic_package_version_file(
      graphConfigVersion.cmake
      VERSION ${PROJECT_VERSION}
      COMPATIBILITY SameMajorVersion)

  install(EXPORT graphTargets
      FILE graphTargets.cmake
      NAMESPACE xmotion::
      DESTINATION lib/cmake/graph)

  configure_file(cmake/graphConfig.cmake.in graphConfig.cmake @ONLY)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/graphConfig.cmake"
      "${CMAKE_CURRENT_BINARY_DIR}/graphConfigVersion.cmake"
      DESTINATION lib/cmake/graph)
endif ()

# Packaging support, for the library built by itself
if (GRAPH_IS_TOP_LEVEL)
  set(CPACK_PACKAGE_VENDOR "Ruixiang Du")
  set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "C++ class templates for graph construction and search.")
  set(CPACK_PACKAGE_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
  set(CPACK_PACKAGE_VERSION_MINOR ${PROJECT_VERSION_MINOR})
  set(CPACK_PACKAGE_VERSION_PATCH ${PROJECT_VERSION_PATCH})
  set(CPACK_PACKAGING_INSTALL_PREFIX "/usr/local")
  set(CPACK_RESOURCE_FILE_LICENSE "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE")
  set(CPACK_RESOURCE_FILE_README "${CMAKE_CURRENT_SOURCE_DIR}/README.md")

  set(CPACK_GENERATOR "DEB")
  set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
  set(CPACK_DEBIAN_PACKAGE_MAINTAINER "Ruixiang Du (ruixiang.du@gmail.com)")
  # set(CPACK_DEBIAN_PACKAGE_DEPENDS "libasio-dev")
  set(CPACK_SOURCE_IGNORE_FILES /.git /dist /.*build.* /\\\\.DS_Store)
  include(CPack)
endif ()
