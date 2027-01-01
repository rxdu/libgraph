# Google tests
message(STATUS "Build unit tests with Google Test.")
# GoogleTest is for the tests of this build. It is not installed or packaged
# with the library.
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
add_subdirectory(googletest)

# reference: https://cliutils.gitlab.io/modern-cmake/chapters/testing/googletest.html
mark_as_advanced(
    BUILD_GMOCK BUILD_GTEST BUILD_SHARED_LIBS
    gmock_build_tests gtest_build_samples gtest_build_tests
    gtest_disable_pthreads gtest_force_shared_crt gtest_hide_internal_symbols
)

# Unit tests, grouped by subject. docs/design/testing.md says what each
# kind of test compares its result with.
add_executable(utests
    # Priority queue
    unit_test/priority_queue_test.cpp
    unit_test/priority_queue_map_test.cpp
    unit_test/pq_with_graph_test.cpp
    # Graph
    unit_test/graph_model_test.cpp
    unit_test/graph_mod_test.cpp
    unit_test/graph_interface_test.cpp
    unit_test/small_functions_test.cpp
    unit_test/search_precondition_test.cpp
    unit_test/astar_heuristic_value_test.cpp
    unit_test/search_context_interface_test.cpp
    unit_test/search_limits_test.cpp
    unit_test/search_entry_points_test.cpp
    unit_test/graph_bigfive_test.cpp
    unit_test/graph_iter_test.cpp
    unit_test/graph_type_test.cpp
    unit_test/advanced_graph_operations_test.cpp
    unit_test/edge_independent_test.cpp
    unit_test/vertex_independent_test.cpp
    unit_test/whole_id_test.cpp
    unit_test/many_edges_test.cpp
    unit_test/stl_iterator_compatibility_test.cpp
    unit_test/state_indexer_test.cpp
    unit_test/caller_namespace_test.cpp
    unit_test/macro_names_test.cpp
    unit_test/over_aligned_test.cpp
    unit_test/parameterized_state_test.cpp
    unit_test/memory_management_test.cpp
    unit_test/error_condition_test.cpp
    unit_test/enhanced_error_handling_test.cpp
    # Tree
    unit_test/tree_model_test.cpp
    unit_test/tree_mod_test.cpp
    unit_test/tree_bigfive_test.cpp
    unit_test/tree_new_features_test.cpp
    # Search results
    unit_test/search_reference_test.cpp
    unit_test/search_variants_test.cpp
    unit_test/traversal_search_test.cpp
    unit_test/search_optimality_test.cpp
    unit_test/cost_order_test.cpp
    unit_test/graph_search_test.cpp
    unit_test/graph_search_inc_test.cpp
    unit_test/bfs_comprehensive_test.cpp
    unit_test/dfs_comprehensive_test.cpp
    unit_test/generic_cost_framework_test.cpp
    unit_test/production_features_test.cpp
    unit_test/determinism_test.cpp
    # Search context
    unit_test/search_context_model_test.cpp
    unit_test/search_context_comprehensive_test.cpp
    unit_test/search_vertex_info_test.cpp
    unit_test/simple_attributes_test.cpp
    # Concurrency
    unit_test/thread_safety_test.cpp
    unit_test/threadsafe_search_test.cpp
    unit_test/concurrent_stress_test.cpp
    # Header warnings and what the headers leave in a program
    unit_test/header_warnings_test.cpp
    unit_test/header_hygiene_test.cpp
    unit_test/graph_reference_overload_test.cpp)
target_link_libraries(utests PRIVATE gtest gmock gtest_main graph)

# A warning in a library header fails the build of these two files, which
# between them call each public entry point. The other test files are
# built without these options.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_source_files_properties(unit_test/header_warnings_test.cpp
        unit_test/graph_reference_overload_test.cpp
        PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wshadow;-Wmismatched-tags;-Werror")
endif()
# tests/support holds reference implementations shared by the tests
target_include_directories(utests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# get_target_property(PRIVATE_HEADERS graph INCLUDE_DIRECTORIES)
target_include_directories(utests PRIVATE ${PRIVATE_HEADERS})

gtest_discover_tests(utests)
add_test(NAME gtest_all COMMAND utests)

# Each public header compiles as the only include of a file, with the
# warnings on. The *_impl.hpp files are parts of the header that includes
# them and are not meant to stand alone.
# A template is compiled in full only where it is used, so an include alone
# does not show that a header brings every definition its templates need.
# Each file of tests/headers_alone includes one header and uses what the
# header declares.
file(GLOB_RECURSE GRAPH_PUBLIC_HEADERS
    RELATIVE ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/include/graph/*.hpp)
set(HEADER_ALONE_SOURCES)
foreach(header ${GRAPH_PUBLIC_HEADERS})
    if(NOT header MATCHES "_impl\\.hpp$")
        string(MAKE_C_IDENTIFIER ${header} header_name)
        set(header_source
            ${CMAKE_CURRENT_BINARY_DIR}/header_alone/${header_name}.cpp)
        file(GENERATE OUTPUT ${header_source}
            CONTENT "#include \"${header}\"\n")
        list(APPEND HEADER_ALONE_SOURCES ${header_source})
    endif()
endforeach()
file(GLOB HEADER_USED_ALONE_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/headers_alone/use_*.cpp)
add_library(headers_alone OBJECT ${HEADER_ALONE_SOURCES}
    ${HEADER_USED_ALONE_SOURCES})
target_include_directories(headers_alone PRIVATE ${PROJECT_SOURCE_DIR}/include)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(headers_alone PRIVATE -Wall -Wextra -Wshadow -Werror)
endif()

# Allocations of a search on a reused context. It replaces the global
# operator new to count, so it is a program of its own.
add_executable(allocation_tests unit_test/search_allocation_test.cpp)
target_link_libraries(allocation_tests PRIVATE gtest gtest_main graph)
gtest_discover_tests(allocation_tests)

# Compiles each code block in README.md and docs/ that includes a library
# header. docs/design/testing.md says what the check covers.
find_program(PYTHON3_EXECUTABLE python3)
if(PYTHON3_EXECUTABLE)
    add_test(NAME doc_snippets
        COMMAND ${PYTHON3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/docs/check_doc_snippets.py
            --compiler ${CMAKE_CXX_COMPILER})
    # Uses of the library that must not compile
    add_test(NAME compile_fail
        COMMAND ${PYTHON3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/compile_fail/check_compile_fail.py
            --compiler ${CMAKE_CXX_COMPILER})
    # The same as C++17, where the cases that hold until C++14 must compile
    add_test(NAME compile_fail_cxx17
        COMMAND ${PYTHON3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/compile_fail/check_compile_fail.py
            --compiler ${CMAKE_CXX_COMPILER} --std c++17)
    # The same in the GNU dialect, where GCC and Clang take more types as
    # arithmetic: a cost type of __float128 is refused there too
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        add_test(NAME compile_fail_gnu
            COMMAND ${PYTHON3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/compile_fail/check_compile_fail.py
                --compiler ${CMAKE_CXX_COMPILER} --std gnu++11)
    endif()
else()
    # A check that cannot run fails, so that a passing run of CTest always
    # includes it
    message(WARNING "python3 not found: the doc_snippets and compile_fail tests will fail")
    set(CHECKS_WITHOUT_PYTHON doc_snippets compile_fail compile_fail_cxx17)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        list(APPEND CHECKS_WITHOUT_PYTHON compile_fail_gnu)
    endif()
    foreach(check ${CHECKS_WITHOUT_PYTHON})
        add_test(NAME ${check}
            COMMAND ${CMAKE_COMMAND} -E echo
                "python3 was not found when the tests were configured: ${check} did not run")
        set_tests_properties(${check} PROPERTIES
            FAIL_REGULAR_EXPRESSION "did not run")
    endforeach()
endif()

# The library as C++11. This program does not link GoogleTest, which makes
# the targets that link it compile as C++17.
add_executable(cxx11_instantiation cxx11/instantiation.cpp)
target_link_libraries(cxx11_instantiation PRIVATE graph)
set_target_properties(cxx11_instantiation PROPERTIES
    CXX_STANDARD 11 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(cxx11_instantiation PRIVATE
        -pedantic-errors -Wall -Wextra -Wshadow -Werror)
endif()
add_test(NAME cxx11_instantiation COMMAND cxx11_instantiation)

# A C++11 program whose own operator new aligns for a state that the
# compiler's operator new would store misaligned, and which says so to the
# library. GCC still warns of the library's `new` of such a type where the
# library's headers are not system headers, as here.
add_executable(cxx11_aligned_by_the_program cxx11/aligned_by_the_program.cpp)
target_link_libraries(cxx11_aligned_by_the_program PRIVATE graph)
target_compile_definitions(cxx11_aligned_by_the_program PRIVATE
    XMOTION_GRAPH_ALLOCATION_IS_ALIGNED)
set_target_properties(cxx11_aligned_by_the_program PROPERTIES
    CXX_STANDARD 11 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(cxx11_aligned_by_the_program PRIVATE
        -pedantic-errors -Wall -Wextra -Wshadow -Werror)
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(cxx11_aligned_by_the_program PRIVATE
        -Wno-aligned-new)
endif()
add_test(NAME cxx11_aligned_by_the_program
    COMMAND cxx11_aligned_by_the_program)

# The range check of a path cost where a floating-point sum is evaluated in
# a wider format than its type. GCC makes x87 arithmetic do so on request.
# -fexcess-precision=fast is what GCC applies outside a strict -std=c++NN: a
# sum then keeps the wider format across an assignment too. Without
# optimization GCC stores every value, which rounds it, so the program is
# optimized in every build type.
#
# The program is also built in the GNU dialect. The tests of the wider
# format do not need it. In that dialect GCC counts the 128-bit integer
# types as integers, and the tests of the library with them and with
# __float128 are in this program because it has the dialect.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND
   CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|i[3-6]86)$")
    add_executable(x87_tests
        x87/path_cost_range_test.cpp
        x87/heuristic_value_test.cpp
        x87/extended_float_value_test.cpp)
    # GCC warns of the narrowing this file is about, with no option to turn
    # that one warning off
    set_source_files_properties(x87/extended_float_value_test.cpp
        PROPERTIES COMPILE_FLAGS -w)
    target_link_libraries(x87_tests PRIVATE gtest gtest_main graph)
    set_target_properties(x87_tests PROPERTIES CXX_EXTENSIONS ON)
    target_compile_options(x87_tests PRIVATE
        -mfpmath=387 -fexcess-precision=fast -O2)
    gtest_discover_tests(x87_tests)
endif()

# The tests that read the overflow flag of the floating-point environment.
# A compiler keeps that environment only where it is told to: without the
# option Clang adds two costs before the test that guards the sum, from -O1
# on. GCC keeps it unless it is told otherwise, and gets its option spelled
# out. Another compiler builds the program with its own defaults.
add_executable(fenv_tests fenv/overflow_flag_test.cpp)
target_link_libraries(fenv_tests PRIVATE gtest gtest_main graph)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(fenv_tests PRIVATE -ffp-exception-behavior=maytrap)
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(fenv_tests PRIVATE -ftrapping-math)
endif()
gtest_discover_tests(fenv_tests)

# The library as another project uses it: as a subdirectory, and as an
# installed package asked for by version. Each test configures, builds and runs
# tests/package. The second installs the library into the build tree first.
# A project that adds the library as a subdirectory installs its own files
# only, unless it turns GRAPH_INSTALL on: package_embedded_install and
# package_embedded_install_on_request install such a project and look.
set(PACKAGE_TEST_PREFIX ${CMAKE_CURRENT_BINARY_DIR}/package_prefix)
math(EXPR PACKAGE_MAJOR_BEFORE "${PROJECT_VERSION_MAJOR} - 1")
# Where the project that turns GRAPH_INSTALL on puts the headers. The install
# then has no folder named include, which a wrong path would name.
set(PACKAGE_TEST_INCLUDE_DIR headers)
# Each build of tests/package starts in an empty folder. A folder left by an
# earlier run holds a cache, and a cached option hides a changed default.
add_test(NAME package_clean
    COMMAND ${CMAKE_COMMAND} -E remove_directory
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_subdirectory)
add_test(NAME package_clean_with_install
    COMMAND ${CMAKE_COMMAND} -E remove_directory
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_subdirectory_with_install)
add_test(NAME package_clean_installed
    COMMAND ${CMAKE_COMMAND} -E remove_directory
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_installed)
set_tests_properties(package_clean PROPERTIES
    FIXTURES_SETUP clean_as_subdirectory)
set_tests_properties(package_clean_with_install PROPERTIES
    FIXTURES_SETUP clean_with_install)
set_tests_properties(package_clean_installed PROPERTIES
    FIXTURES_SETUP clean_as_installed)
add_test(NAME package_as_subdirectory
    COMMAND ${CMAKE_CTEST_COMMAND} --build-and-test
        ${CMAKE_CURRENT_SOURCE_DIR}/package
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_subdirectory
        --build-generator ${CMAKE_GENERATOR}
        --build-options -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
            -DLIBGRAPH_SOURCE=${PROJECT_SOURCE_DIR}
        --test-command consumer)
add_test(NAME package_install
    COMMAND ${CMAKE_COMMAND} -DCMAKE_INSTALL_PREFIX=${PACKAGE_TEST_PREFIX}
        -P ${PROJECT_BINARY_DIR}/cmake_install.cmake)
add_test(NAME package_as_installed
    COMMAND ${CMAKE_CTEST_COMMAND} --build-and-test
        ${CMAKE_CURRENT_SOURCE_DIR}/package
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_installed
        --build-generator ${CMAKE_GENERATOR}
        --build-options -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
            -DCMAKE_PREFIX_PATH=${PACKAGE_TEST_PREFIX}
            -DLIBGRAPH_VERSION=${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
            -DLIBGRAPH_VERSION_BEFORE=${PACKAGE_MAJOR_BEFORE}.0
        --test-command consumer)
add_test(NAME package_embedded_install
    COMMAND ${CMAKE_COMMAND}
        -DBUILD_DIR=${CMAKE_CURRENT_BINARY_DIR}/package_as_subdirectory
        -DPREFIX=${CMAKE_CURRENT_BINARY_DIR}/package_embedded_prefix
        -DEXPECT_LIBRARY=OFF
        -DHEADERS=${PROJECT_SOURCE_DIR}/include
        -DINCLUDE_DIR=${PACKAGE_TEST_INCLUDE_DIR}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/package/check_install.cmake)
add_test(NAME package_as_subdirectory_with_install
    COMMAND ${CMAKE_CTEST_COMMAND} --build-and-test
        ${CMAKE_CURRENT_SOURCE_DIR}/package
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_subdirectory_with_install
        --build-generator ${CMAKE_GENERATOR}
        --build-options -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
            -DLIBGRAPH_SOURCE=${PROJECT_SOURCE_DIR} -DLIBGRAPH_INSTALL=ON
            -DCMAKE_INSTALL_INCLUDEDIR=${PACKAGE_TEST_INCLUDE_DIR}
        --test-command consumer)
add_test(NAME package_embedded_install_on_request
    COMMAND ${CMAKE_COMMAND}
        -DBUILD_DIR=${CMAKE_CURRENT_BINARY_DIR}/package_as_subdirectory_with_install
        -DPREFIX=${CMAKE_CURRENT_BINARY_DIR}/package_embedded_prefix_on_request
        -DEXPECT_LIBRARY=ON
        -DHEADERS=${PROJECT_SOURCE_DIR}/include
        -DINCLUDE_DIR=${PACKAGE_TEST_INCLUDE_DIR}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/package/check_install.cmake)
# The install just made, whose headers lie in a folder of the project's choice
add_test(NAME package_clean_installed_elsewhere
    COMMAND ${CMAKE_COMMAND} -E remove_directory
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_installed_elsewhere)
add_test(NAME package_as_installed_elsewhere
    COMMAND ${CMAKE_CTEST_COMMAND} --build-and-test
        ${CMAKE_CURRENT_SOURCE_DIR}/package
        ${CMAKE_CURRENT_BINARY_DIR}/package_as_installed_elsewhere
        --build-generator ${CMAKE_GENERATOR}
        --build-options -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
            -DCMAKE_PREFIX_PATH=${CMAKE_CURRENT_BINARY_DIR}/package_embedded_prefix_on_request
            -DLIBGRAPH_VERSION=${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
            -DLIBGRAPH_VERSION_BEFORE=${PACKAGE_MAJOR_BEFORE}.0
        --test-command consumer)
add_test(NAME package_cpack_version
    COMMAND ${CMAKE_COMMAND}
        -DCPACK_CONFIG=${PROJECT_BINARY_DIR}/CPackConfig.cmake
        -DVERSION=${PROJECT_VERSION}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/package/check_cpack_version.cmake)
set_tests_properties(package_clean_installed_elsewhere PROPERTIES
    FIXTURES_SETUP clean_as_installed_elsewhere)
set_tests_properties(package_as_installed_elsewhere PROPERTIES
    FIXTURES_REQUIRED "embedded_install;clean_as_installed_elsewhere")
set_tests_properties(package_as_subdirectory PROPERTIES
    FIXTURES_SETUP embedded_build
    FIXTURES_REQUIRED clean_as_subdirectory)
set_tests_properties(package_embedded_install PROPERTIES
    FIXTURES_REQUIRED embedded_build)
set_tests_properties(package_as_subdirectory_with_install PROPERTIES
    FIXTURES_SETUP embedded_build_with_install
    FIXTURES_REQUIRED clean_with_install)
set_tests_properties(package_embedded_install_on_request PROPERTIES
    FIXTURES_SETUP embedded_install
    FIXTURES_REQUIRED embedded_build_with_install)
set_tests_properties(package_install PROPERTIES FIXTURES_SETUP package_prefix)
set_tests_properties(package_as_installed PROPERTIES
    FIXTURES_REQUIRED "package_prefix;clean_as_installed")

# Timing and scaling measurements. They assert on wall-clock time, so they
# are built with the tests and registered with CTest under no name: a loaded
# machine must not fail a build. Run ./bin/timing_tests by hand.
add_executable(timing_tests
    benchmark/cost_growth_test.cpp
    benchmark/performance_scaling_test.cpp
    benchmark/timing_bounds_test.cpp)
target_link_libraries(timing_tests PRIVATE gtest gtest_main graph)

# Time and allocations of one search. It replaces the global operator new,
# so it is a program of its own. Run ./bin/search_bench by hand; for figures
# to quote, build it with -O2 as its header says.
add_executable(search_bench benchmark/search_bench.cpp)
target_link_libraries(search_bench PRIVATE graph)

# additional tests 
add_subdirectory(devel_test)
