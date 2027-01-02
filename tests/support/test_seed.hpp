/*
 * test_seed.hpp
 *
 * Test support: the seed of a test's random inputs. A test has a fixed seed,
 * so that a run of the suite repeats the last one. With the environment
 * variable LIBGRAPH_TEST_SEED set, each of those seeds is replaced by one
 * made from the variable's value, so that the same tests look at inputs no
 * run before had. tests/fresh_seeds/fresh_seed_check.py sets it.
 *
 * Copyright (c) 2027 Ruixiang Du (rdu)
 */

#ifndef GRAPH_TEST_SUPPORT_TEST_SEED_HPP
#define GRAPH_TEST_SUPPORT_TEST_SEED_HPP

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace xmotion {
namespace test_support {

/// The value of LIBGRAPH_TEST_SEED, or 0 if it is not set
/// @throws std::runtime_error if it is anything but a whole number from 1 to
///         2^64 - 1, so that a mistyped value does not pass as "not set"
inline std::uint64_t RunSeed() {
    const char* text = std::getenv("LIBGRAPH_TEST_SEED");
    if (text == nullptr) return 0;
    const std::string digits(text);
    std::uint64_t value = 0;
    bool valid = !digits.empty();
    for (char c : digits) {
        const std::uint64_t digit = static_cast<std::uint64_t>(c - '0');
        if (c < '0' || c > '9' || value > (UINT64_MAX - digit) / 10) {
            valid = false;
            break;
        }
        value = value * 10 + digit;
    }
    if (!valid || value == 0) {
        throw std::runtime_error("LIBGRAPH_TEST_SEED is not a whole number "
                                 "from 1 to 2^64 - 1: '" + digits + "'");
    }
    return value;
}

/// The seed for a generator whose fixed seed is `fixed`. Call it from a test:
/// it records that the test takes the run's seed, which is how
/// fresh_seed_check.py finds the tests to repeat.
inline unsigned TestSeed(unsigned fixed) {
    const std::uint64_t run_seed = RunSeed();
    if (run_seed == 0) return fixed;
    ::testing::Test::RecordProperty("takes_run_seed", 1);
    // SplitMix64, so that neighbouring values give unrelated seeds
    std::uint64_t mixed = run_seed * 0x9E3779B97F4A7C15u + fixed;
    mixed = (mixed ^ (mixed >> 30)) * 0xBF58476D1CE4E5B9u;
    mixed = (mixed ^ (mixed >> 27)) * 0x94D049BB133111EBu;
    return static_cast<unsigned>((mixed ^ (mixed >> 31)) >> 32);
}

}  // namespace test_support
}  // namespace xmotion

#endif  // GRAPH_TEST_SUPPORT_TEST_SEED_HPP
