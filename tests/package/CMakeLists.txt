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
else()
    # LIBGRAPH_VERSION is the version the consumer asks for
    find_package(graph ${LIBGRAPH_VERSION} REQUIRED)
endif()

add_executable(consumer consumer.cpp)
target_link_libraries(consumer PRIVATE xmotion::graph)
