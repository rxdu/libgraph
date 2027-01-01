/*
 * exceptions.hpp
 *
 * Custom exception hierarchy for libgraph
 * Provides detailed error information for better debugging and error handling
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_EXCEPTIONS_HPP
#define XMOTION_GRAPH_EXCEPTIONS_HPP

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace xmotion {

/**
 * @brief Base exception class for all graph-related errors
 * 
 * The exceptions this header defines derive from it. A block that catches it
 * does not catch an exception of the standard library, nor one that the
 * caller's own code throws. Those of the standard library derive from
 * std::exception. A call can throw them itself or through a container it
 * uses, for example:
 * - std::out_of_range and std::bad_cast, from reading an attribute that is
 *   not there or holds another type
 * - std::out_of_range, from an empty DynamicPriorityQueue
 * - std::overflow_error, from SearchContext::IncrementContextCounter()
 * - std::length_error or std::bad_alloc, from a size too large to reserve.
 *   Graph::reserve() may also return for a size near the largest one: the
 *   standard library's hash table decides
 * - std::bad_alloc, from any call that allocates
 */
class GraphException : public std::runtime_error {
public:
    explicit GraphException(const std::string& message) 
        : std::runtime_error("Graph Error: " + message) {}
        
    explicit GraphException(const char* message)
        : std::runtime_error(std::string("Graph Error: ") + message) {}
};

/**
 * @brief Exception thrown when invalid arguments are passed to graph operations
 * 
 * Thrown by:
 * - Every search entry point that takes a graph pointer, and
 *   SearchContext::ReconstructPath(), for a null pointer
 * - Graph::ValidateEdgeWeight() and Graph::ValidateAllEdgeWeights(), for an
 *   arithmetic cost type, for a weight that is negative, NaN or infinite
 * - Dijkstra and AStar, for an arithmetic cost type, for a cost that is
 *   negative, NaN or infinite on an edge the search looks at, see
 *   SearchStrategy::AcceptsEdgeCost()
 * - SearchAlgorithm with a strategy of the caller's own, for the cost of
 *   such an edge that AcceptsEdgeCostImpl() of the strategy refuses
 * - Dijkstra and AStar, when a search starts with a comparator of costs
 *   that orders CostTraits<Cost>::infinity() before the cost of an empty
 *   path
 * - Dijkstra and AStar, for an arithmetic cost type, when a path cost would
 *   reach or pass CostTraits<Cost>::infinity()
 * - AStar, for an arithmetic cost type, for a heuristic value that is
 *   negative, NaN or infinite, or that the cost type cannot hold
 * - SearchContext::ReconstructPath() with a path cost, and the results of
 *   BFS, of DFS and of SearchAlgorithm with a strategy of the caller's own,
 *   for an integer cost type, when the sum of the edge costs of the path
 *   leaves the range of the type
 *
 * A build with -ffinite-math-only, which -ffast-math includes, can take
 * the tests for NaN and infinity away: see docs/guides/advanced_features.md,
 * "Edge Costs a Search Refuses".
 */
class InvalidArgumentError : public GraphException {
public:
    explicit InvalidArgumentError(const std::string& message)
        : GraphException("Invalid Argument - " + message) {}
        
    explicit InvalidArgumentError(const char* message)
        : GraphException(std::string("Invalid Argument - ") + message) {}
};

/**
 * @brief Exception thrown when attempting operations on non-existent vertices or edges
 * 
 * Thrown by:
 * - Graph::GetVertexSafe(), for an id the graph does not hold
 * - Graph::GetEdgeWeight(), for an edge the graph does not hold
 * - Tree::GetParentVertex(), for a vertex the tree does not hold
 * - SearchContext::GetSearchInfo() const and
 *   SearchContext::GetVertexAttribute(),
 *   for a vertex the context holds nothing for
 */
class ElementNotFoundError : public GraphException {
private:
    int64_t element_id_;
    std::string element_type_;
    
public:
    ElementNotFoundError(const std::string& element_type, int64_t element_id)
        : GraphException(element_type + " with ID " + std::to_string(element_id) + " not found"),
          element_id_(element_id), element_type_(element_type) {}
          
    ElementNotFoundError(const std::string& element_type, const std::string& message)
        : GraphException(element_type + " not found: " + message),
          element_id_(-1), element_type_(element_type) {}
    
    /// The id the error was made with, or -1 if it was made with a message
    int64_t GetElementId() const noexcept { return element_id_; }
    const std::string& GetElementType() const noexcept { return element_type_; }
};

/**
 * @brief Exception thrown when graph structure constraints are violated
 * 
 * Thrown by:
 * - Tree::AddEdge(), Tree::AddEdges() and Tree::AddUndirectedEdge(), for an
 *   edge that would not leave a tree
 * - Tree::GetParentVertex(), for a vertex that has more than one parent
 */
class StructureViolationError : public GraphException {
private:
    std::string constraint_;
    
public:
    explicit StructureViolationError(const std::string& constraint, const std::string& message)
        : GraphException("Structure violation (" + constraint + "): " + message),
          constraint_(constraint) {}
          
    const std::string& GetConstraint() const noexcept { return constraint_; }
};

/**
 * @brief Exception thrown when graph data is corrupted or inconsistent
 * 
 * Thrown by:
 * - Graph::ValidateStructure(), naming the first invariant that does not
 *   hold
 * - SearchContext::ReconstructPath(), when the parent links form a cycle,
 *   and its form with a path cost also when no edge of the graph joins a
 *   vertex of the path to its parent
 * - SearchAlgorithm in the same two cases, when a function of a strategy of
 *   the caller's own has changed the parent or the checked mark of a vertex
 */
class DataCorruptionError : public GraphException {
private:
    std::string corruption_type_;
    
public:
    explicit DataCorruptionError(const std::string& corruption_type)
        : GraphException("Data corruption detected: " + corruption_type),
          corruption_type_(corruption_type) {}
          
    DataCorruptionError(const std::string& corruption_type, const std::string& details)
        : GraphException("Data corruption (" + corruption_type + "): " + details),
          corruption_type_(corruption_type) {}
          
    const std::string& GetCorruptionType() const noexcept { return corruption_type_; }
};

} // namespace xmotion

#endif  // XMOTION_GRAPH_EXCEPTIONS_HPP
