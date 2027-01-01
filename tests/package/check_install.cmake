# Installs a build of tests/package into an empty prefix and checks what is
# there. A project that adds the library with add_subdirectory installs its
# own files only, unless it turned GRAPH_INSTALL on.
#
#   cmake -DBUILD_DIR=<build of tests/package> -DPREFIX=<empty folder>
#         -DEXPECT_LIBRARY=<ON|OFF> -DHEADERS=<include folder of the source>
#         -DINCLUDE_DIR=<where the install puts the headers>
#         -P check_install.cmake
foreach(name BUILD_DIR PREFIX EXPECT_LIBRARY HEADERS INCLUDE_DIR)
    if(NOT DEFINED ${name})
        message(FATAL_ERROR "${name} is not set")
    endif()
endforeach()

file(REMOVE_RECURSE "${PREFIX}")
execute_process(
    COMMAND ${CMAKE_COMMAND} -DCMAKE_INSTALL_PREFIX=${PREFIX}
        -P ${BUILD_DIR}/cmake_install.cmake
    RESULT_VARIABLE result OUTPUT_QUIET)
if(result)
    message(FATAL_ERROR "the install of ${BUILD_DIR} failed")
endif()

# The project's own file is there either way, so an empty prefix does not
# pass for "the library was left out"
if(NOT EXISTS "${PREFIX}/bin/consumer")
    message(FATAL_ERROR "the install holds no bin/consumer")
endif()

file(GLOB_RECURSE installed RELATIVE "${PREFIX}" "${PREFIX}/*")
list(REMOVE_ITEM installed bin/consumer)
if(EXPECT_LIBRARY)
    # Every header of the source, and no other file
    file(GLOB_RECURSE source_headers RELATIVE "${HEADERS}" "${HEADERS}/*")
    file(GLOB_RECURSE installed_headers
        RELATIVE "${PREFIX}/${INCLUDE_DIR}" "${PREFIX}/${INCLUDE_DIR}/*")
    list(SORT source_headers)
    list(SORT installed_headers)
    if(NOT source_headers OR
            NOT "${source_headers}" STREQUAL "${installed_headers}")
        message(FATAL_ERROR "the install holds the headers "
            "${installed_headers}, and the source ${source_headers}")
    endif()
    foreach(file lib/cmake/graph/graphConfig.cmake
            lib/cmake/graph/graphConfigVersion.cmake
            lib/cmake/graph/graphTargets.cmake)
        if(NOT EXISTS "${PREFIX}/${file}")
            message(FATAL_ERROR "GRAPH_INSTALL is on and the install holds no "
                "${file}")
        endif()
    endforeach()
elseif(installed)
    message(FATAL_ERROR "the install of a project that adds the library "
        "with add_subdirectory holds files of the library: ${installed}")
endif()
