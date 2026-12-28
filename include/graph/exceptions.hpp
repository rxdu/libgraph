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
 * This provides a common base for all graph library exceptions,
 * allowing users to catch all graph errors with a single catch block.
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
 * - SearchAlgorithm::Search(), for a null graph pointer
 * - Graph::ValidateEdgeWeight(), for a weight that is NaN or infinite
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
 * - SearchContext::GetSearchInfo() const and SearchContext::ReconstructPath(),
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
    
    int64_t GetElementId() const noexcept { return element_id_; }
    const std::string& GetElementType() const noexcept { return element_type_; }
};

/**
 * @brief Exception thrown when graph structure constraints are violated
 * 
 * Thrown by:
 * - Tree::AddEdge(), and AddEdges() and AddUndirectedEdge() which call it,
 *   for an edge that would not leave a tree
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
 * @brief An error of a search algorithm
 * 
 * The library throws this class nowhere.
 */
class SearchError : public GraphException {
private:
    std::string algorithm_;
    
public:
    SearchError(const std::string& algorithm, const std::string& message)
        : GraphException("Search error in " + algorithm + ": " + message),
          algorithm_(algorithm) {}
          
    const std::string& GetAlgorithm() const noexcept { return algorithm_; }
};

/**
 * @brief A lack of memory
 * 
 * The library throws this class nowhere. An operation that cannot get
 * memory lets std::bad_alloc through.
 */
class MemoryError : public GraphException {
private:
    size_t requested_size_;
    
public:
    explicit MemoryError(const std::string& message)
        : GraphException("Memory error: " + message), requested_size_(0) {}
        
    MemoryError(const std::string& message, size_t requested_size)
        : GraphException("Memory error: " + message + " (requested: " + 
                        std::to_string(requested_size) + " bytes)"),
          requested_size_(requested_size) {}
          
    size_t GetRequestedSize() const noexcept { return requested_size_; }
};

/**
 * @brief An operation that is not supported
 * 
 * The library throws this class nowhere.
 */
class UnsupportedOperationError : public GraphException {
private:
    std::string operation_;
    
public:
    explicit UnsupportedOperationError(const std::string& operation)
        : GraphException("Unsupported operation: " + operation),
          operation_(operation) {}
          
    UnsupportedOperationError(const std::string& operation, const std::string& reason)
        : GraphException("Unsupported operation '" + operation + "': " + reason),
          operation_(operation) {}
          
    const std::string& GetOperation() const noexcept { return operation_; }
};

/**
 * @brief Exception thrown when graph data is corrupted or inconsistent
 * 
 * Thrown by:
 * - Graph::ValidateStructure(), naming the first invariant that does not
 *   hold
 * - SearchContext::ReconstructPath(), when the parent links form a cycle or
 *   name an edge the graph no longer has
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
