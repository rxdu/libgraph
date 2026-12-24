# Google tests
message(STATUS "Build unit tests with Google Test.")
add_subdirectory(googletest)

# reference: https://cliutils.gitlab.io/modern-cmake/chapters/testing/googletest.html
mark_as_advanced(
    BUILD_GMOCK BUILD_GTEST BUILD_SHARED_LIBS
    gmock_build_tests gtest_build_samples gtest_build_tests
    gtest_disable_pthreads gtest_force_shared_crt gtest_hide_internal_symbols
)

# add unit tests
add_executable(utests 
    unit_test/state_indexer_test.cpp
    unit_test/priority_queue_test.cpp
    unit_test/priority_queue_map_test.cpp
    unit_test/enhanced_error_handling_test.cpp
    unit_test/stl_iterator_compatibility_test.cpp
    unit_test/pq_with_graph_test.cpp
    unit_test/graph_bigfive_test.cpp
    unit_test/graph_type_test.cpp
    unit_test/graph_mod_test.cpp
    unit_test/graph_iter_test.cpp
    unit_test/graph_search_test.cpp
    unit_test/graph_search_inc_test.cpp
    unit_test/tree_bigfive_test.cpp
    unit_test/tree_mod_test.cpp
    unit_test/tree_new_features_test.cpp
    # New critical safety tests
    unit_test/edge_independent_test.cpp
    unit_test/vertex_independent_test.cpp
    unit_test/error_condition_test.cpp
    # Memory and thread safety tests
    unit_test/memory_management_test.cpp
    unit_test/thread_safety_test.cpp
    # Thread-safe search algorithm tests
    unit_test/threadsafe_search_test.cpp
    # Parameterized tests for different state types
    unit_test/parameterized_state_test.cpp
    # Simple attribute system tests
    unit_test/simple_attributes_test.cpp
    # Generic cost framework tests
    unit_test/generic_cost_framework_test.cpp
    # Comprehensive coverage tests
    unit_test/dfs_comprehensive_test.cpp
    unit_test/bfs_comprehensive_test.cpp
    unit_test/advanced_graph_operations_test.cpp
    unit_test/search_context_comprehensive_test.cpp
    # Production readiness tests (Phase 4)
    unit_test/determinism_test.cpp
    unit_test/concurrent_stress_test.cpp
    unit_test/production_features_test.cpp
    unit_test/search_optimality_test.cpp
    # Model-based and reference-checked tests (see tests/support)
    unit_test/graph_model_test.cpp
    unit_test/tree_model_test.cpp
    unit_test/search_context_model_test.cpp
    unit_test/search_reference_test.cpp
    unit_test/search_variants_test.cpp)
target_link_libraries(utests PRIVATE gtest gmock gtest_main graph)
# tests/support holds reference implementations shared by the tests
target_include_directories(utests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# get_target_property(PRIVATE_HEADERS graph INCLUDE_DIRECTORIES)
target_include_directories(utests PRIVATE ${PRIVATE_HEADERS})

gtest_discover_tests(utests)
add_test(NAME gtest_all COMMAND utests)

# Timing and scaling measurements. They assert on wall-clock time, so they
# are built with the tests and registered with CTest under no name: a loaded
# machine must not fail a build. Run ./bin/timing_tests by hand.
add_executable(timing_tests
    benchmark/performance_scaling_test.cpp
    benchmark/timing_bounds_test.cpp)
target_link_libraries(timing_tests PRIVATE gtest gtest_main graph)

# additional tests 
add_subdirectory(devel_test)
