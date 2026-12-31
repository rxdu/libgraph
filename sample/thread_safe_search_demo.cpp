/*
 * thread_safe_search_demo.cpp
 *
 * Created on: Aug 2025
 * Description: Demonstrates thread-safe search capabilities using SearchContext
 *
 * This example shows how to:
 * 1. Use SearchContext for thread-safe searches
 * 2. Run concurrent searches on the same graph
 * 3. Search with and without a SearchContext of your own
 * 4. Read a vertex's search data and set custom attributes after a search
 */

#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/astar.hpp"

using namespace xmotion;

// Simple grid node for pathfinding demo
struct GridNode {
    int x, y;
    int id;
    
    GridNode(int x_val = 0, int y_val = 0) 
        : x(x_val), y(y_val), id(y_val * 10 + x_val) {}
    
    int64_t GetId() const { return id; }
    
    bool operator==(const GridNode& other) const {
        return x == other.x && y == other.y;
    }
    
    friend std::ostream& operator<<(std::ostream& os, const GridNode& node) {
        return os << "(" << node.x << "," << node.y << ")";
    }
};

// Manhattan distance heuristic
double ManhattanHeuristic(const GridNode& from, const GridNode& to) {
    return std::abs(from.x - to.x) + std::abs(from.y - to.y);
}

// Create a simple 5x5 grid graph
Graph<GridNode, double> CreateGridGraph() {
    Graph<GridNode, double> graph;
    
    // Add all nodes
    for (int y = 0; y < 5; ++y) {
        for (int x = 0; x < 5; ++x) {
            graph.AddVertex(GridNode(x, y));
        }
    }
    
    // Add edges (4-connectivity)
    for (int y = 0; y < 5; ++y) {
        for (int x = 0; x < 5; ++x) {
            GridNode current(x, y);
            
            // Right neighbor
            if (x < 4) {
                graph.AddEdge(current, GridNode(x + 1, y), 1.0);
            }
            
            // Down neighbor  
            if (y < 4) {
                graph.AddEdge(current, GridNode(x, y + 1), 1.0);
            }
            
            // Left neighbor
            if (x > 0) {
                graph.AddEdge(current, GridNode(x - 1, y), 1.0);
            }
            
            // Up neighbor
            if (y > 0) {
                graph.AddEdge(current, GridNode(x, y - 1), 1.0);
            }
        }
    }
    
    return graph;
}

// Thread-safe search function
std::mutex output_mutex;

void ThreadSafeSearchWorker(const Graph<GridNode, double>* graph, 
                           int thread_id, 
                           GridNode start, 
                           GridNode goal,
                           const std::string& algorithm) {
    
    Path<GridNode> path;
    std::size_t nodes_expanded = 0;
    
    // A search can throw, for an edge of negative cost for example. An
    // exception that leaves the function of a std::thread ends the program.
    try {
        // Each thread gets its own SearchContext for thread safety
        SearchContext<GridNode, double, DefaultIndexer<GridNode>> context;
        if (algorithm == "dijkstra") {
            path = Dijkstra::Search(graph, context, start, goal);
        } else if (algorithm == "astar") {
            path = AStar::Search(graph, context, start, goal, ManhattanHeuristic);
        }
        nodes_expanded = context.GetNodesExpanded();
    } catch (const std::exception& e) {
        std::lock_guard<std::mutex> lock(output_mutex);
        std::cerr << "Thread " << thread_id << " failed: " << e.what() << std::endl;
        return;
    }
    
    // Thread-safe output
    {
        std::lock_guard<std::mutex> lock(output_mutex);
        
        std::cout << "Thread " << thread_id << " (" << algorithm << "): ";
        std::cout << "Path from " << start << " to " << goal << ": ";
        
        if (path.empty()) {
            std::cout << "No path found";
        } else {
            std::cout << "Found path with " << path.size() << " nodes: ";
            for (size_t i = 0; i < path.size() && i < 3; ++i) {
                std::cout << path[i];
                if (i < path.size() - 1 && i < 2) std::cout << " -> ";
                if (i == 2 && path.size() > 3) std::cout << " -> ... -> " << path.back();
            }
        }
        
        std::cout << " (Expanded " << nodes_expanded << " nodes)";
        
        std::cout << std::endl;
    }
}

void DemoThreadSafeSearch() {
    std::cout << "\n=== Thread-Safe Search Demo ===\n";
    
    auto graph = CreateGridGraph();
    
    std::cout << "Created 5x5 grid graph with " << graph.GetVertexCount() 
              << " vertices and " << graph.GetEdgeCount() << " edges\n\n";
    
    // Launch multiple threads doing concurrent searches
    std::vector<std::thread> threads;
    
    // Different search scenarios
    std::vector<std::tuple<GridNode, GridNode, std::string>> search_tasks = {
        {GridNode(0, 0), GridNode(4, 4), "dijkstra"},  // Corner to corner
        {GridNode(0, 0), GridNode(4, 4), "astar"},     // Same path with A*
        {GridNode(2, 2), GridNode(0, 0), "dijkstra"},  // Center to corner
        {GridNode(1, 1), GridNode(3, 3), "astar"},     // Diagonal search
        {GridNode(4, 0), GridNode(0, 4), "dijkstra"},  // Other diagonal
        {GridNode(2, 0), GridNode(2, 4), "astar"},     // Vertical search
    };
    
    // Launch all threads
    for (size_t i = 0; i < search_tasks.size(); ++i) {
        threads.emplace_back(ThreadSafeSearchWorker, 
                           &graph, 
                           i + 1,
                           std::get<0>(search_tasks[i]),
                           std::get<1>(search_tasks[i]),
                           std::get<2>(search_tasks[i]));
    }
    
    // Wait for all threads to complete
    for (auto& thread : threads) {
        thread.join();
    }
    
    std::cout << "\nAll concurrent searches completed successfully!\n";
}

void DemoSearchWithAndWithoutAContext() {
    std::cout << "\n=== Search With and Without a Context Demo ===\n";
    
    auto graph = CreateGridGraph();
    GridNode start(0, 0);
    GridNode goal(4, 4);
    
    std::cout << "Comparing search from " << start << " to " << goal << ":\n\n";
    
    // Without a context: the search makes one for the call
    std::cout << "1. Without a context (the search makes one for the call):\n";
    auto simple_path = Dijkstra::Search(&graph, start, goal);
    std::cout << "   Path length: " << simple_path.size() << " nodes\n";
    
    // With a context of the caller's: it can be read after the search and
    // reused for the next one
    std::cout << "\n2. With a SearchContext of your own:\n";
    SearchContext<GridNode, double, DefaultIndexer<GridNode>> context;
    auto context_path = Dijkstra::Search(&graph, context, start, goal);
    std::cout << "   Path length: " << context_path.size() << " nodes\n";
    std::cout << "   Nodes expanded: " << context.GetNodesExpanded() << "\n";
    
    // Show context capabilities
    std::cout << "\n3. SearchContext capabilities:\n";
    if (context.HasSearchInfo(start.id)) {
        auto& start_info = context.GetSearchInfo(start.id);
        std::cout << "   Start node cost: " << start_info.GetGCost() << "\n";
        std::cout << "   Start node checked: " << start_info.GetChecked() << "\n";
        
        // Add custom attributes
        start_info.SetAttribute("algorithm_used", std::string("dijkstra"));
        start_info.SetAttribute("search_id", 42);
        
        std::cout << "   Custom attribute 'algorithm_used': " 
                  << start_info.GetAttribute<std::string>("algorithm_used") << "\n";
        std::cout << "   Custom attribute 'search_id': " 
                  << start_info.GetAttribute<int>("search_id") << "\n";
    }
    
    // Context reuse
    std::cout << "\n4. Context reuse (efficient for multiple searches):\n";
    context.Reset();  // Reset for reuse (more efficient than Clear)
    auto reused_path = AStar::Search(&graph, context, GridNode(1, 1), GridNode(3, 3), ManhattanHeuristic);
    std::cout << "   Second search path length: " << reused_path.size() << " nodes\n";
    std::cout << "   Nodes expanded in second search: " << context.GetNodesExpanded() << "\n";
}

int main() {
    std::cout << "Thread-Safe Search Framework Demo\n";
    std::cout << "==================================\n";
    
    DemoThreadSafeSearch();
    DemoSearchWithAndWithoutAContext();
    
    std::cout << "\n=== Key Takeaways ===\n";
    std::cout << "1. Use SearchContext for thread-safe concurrent searches\n";
    std::cout << "2. Each thread should have its own SearchContext instance\n";
    std::cout << "3. A SearchContext keeps custom attributes of a vertex until the next search or Reset()\n";
    std::cout << "4. Reset() clears a context and keeps its entries; Clear() frees them\n";
    std::cout << "5. A search gives the same path with or without a context of your own\n";
    std::cout << "6. Context reuse is more efficient than creating new contexts\n";
    
    return 0;
}
