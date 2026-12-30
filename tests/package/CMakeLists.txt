# A project that uses the library the two ways README.md gives: as a
# subdirectory of its own tree, and as an installed package. CTest configures,
# builds and runs it; see tests/CMakeLists.txt.
cmake_minimum_required(VERSION 3.10.2)
project(graph_consumer CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(LIBGRAPH_SOURCE)
    # As README.md tells a project to ask for the library's install rules
    if(LIBGRAPH_INSTALL)
        set(GRAPH_INSTALL ON)
    else()
        # An option of this name belongs to this project: the library builds
        # its samples only when it is the project being built. The project
        # that asks for the install leaves the name alone, to see below that
        # the library does too.
        set(BUILD_SAMPLES ON CACHE BOOL "" FORCE)
    endif()
    # Empty, unless the environment gives one
    set(build_type_before "${CMAKE_BUILD_TYPE}")
    add_subdirectory(${LIBGRAPH_SOURCE} libgraph)
    if(TARGET simple_graph_demo)
        message(FATAL_ERROR "the library added its samples to this project")
    endif()
    # The library leaves the settings of the project that adds it alone
    if(NOT "${CMAKE_BUILD_TYPE}" STREQUAL "${build_type_before}")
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
    # This project is C++ only, and the library needs no other language: it
    # must not make the project look for a C compiler
    get_property(languages GLOBAL PROPERTY ENABLED_LANGUAGES)
    foreach(language ${languages})
        if(NOT language STREQUAL "CXX")
            message(FATAL_ERROR "the library enabled the language "
                "${language} in this project")
        endif()
    endforeach()
    # The options of the library's own build have names a project may use
    # for options of its own, so the library does not put them in the cache
    set(library_options
        STATIC_CHECK COVERAGE_CHECK ENABLE_ASAN ENABLE_UBSAN ENABLE_TSAN)
    if(LIBGRAPH_INSTALL)
        list(APPEND library_options BUILD_SAMPLES)
    endif()
    foreach(name ${library_options})
        get_property(in_cache CACHE ${name} PROPERTY TYPE SET)
        if(in_cache)
            message(FATAL_ERROR "the library put the option ${name} into "
                "the cache of this project")
        endif()
    endforeach()
else()
    # A project written for the major version before must not get this one.
    # Only the install under test is searched: the machine may have an older
    # version of its own.
    find_package(graph ${LIBGRAPH_VERSION_BEFORE} QUIET
        PATHS ${CMAKE_PREFIX_PATH} NO_DEFAULT_PATH)
    if(graph_FOUND)
        message(FATAL_ERROR "the package was found for a project that asks "
            "for version ${LIBGRAPH_VERSION_BEFORE}")
    endif()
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

# What this project installs. tests/package/check_install.cmake looks at the
# result for files of the library.
install(TARGETS consumer RUNTIME DESTINATION bin)
