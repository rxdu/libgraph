# A project that uses the library the two ways README.md gives: as a
# subdirectory of its own tree, and as an installed package. CTest configures,
# builds and runs it; see tests/CMakeLists.txt.
cmake_minimum_required(VERSION 3.10.2)
project(graph_consumer CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(LIBGRAPH_SOURCE)
    set(BUILD_SAMPLES OFF CACHE BOOL "" FORCE)
    add_subdirectory(${LIBGRAPH_SOURCE} libgraph)
    # The library leaves the settings of the project that adds it alone
    if(CMAKE_BUILD_TYPE)
        message(FATAL_ERROR "the library set the build type of this project "
            "to '${CMAKE_BUILD_TYPE}'")
    endif()
    if(DEFINED BUILD_TESTING)
        message(FATAL_ERROR "the library defined BUILD_TESTING as "
            "'${BUILD_TESTING}' for this project")
    endif()
    if(EXISTS "${CMAKE_BINARY_DIR}/CPackConfig.cmake")
        message(FATAL_ERROR "the library wrote the package settings of this "
            "project")
    endif()
else()
    # LIBGRAPH_VERSION is the version the consumer asks for
    find_package(graph ${LIBGRAPH_VERSION} REQUIRED)
    # An install of the library holds the library only
    foreach(prefix ${CMAKE_PREFIX_PATH})
        if(EXISTS "${prefix}/include/gtest")
            message(FATAL_ERROR "the install of the library holds GoogleTest")
        endif()
    endforeach()
endif()

add_executable(consumer consumer.cpp)
target_link_libraries(consumer PRIVATE xmotion::graph)
