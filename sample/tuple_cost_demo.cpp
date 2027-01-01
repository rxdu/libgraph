/*
 * tuple_cost_demo.cpp
 * 
 * Demonstrates a cost type that keeps its criteria in a std::tuple, in a
 * network routing scenario. The tuple compares lexicographically, so each
 * comparison operator of the cost type is one line that forwards to it.
 * 
 * Example use case:
 * - Network routing with priority levels, distance, and latency optimization
 */

#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <tuple>
#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

namespace xmotion {

/**
 * @brief Using std::tuple for automatic lexicographic comparison
 * 
 * std::tuple provides built-in lexicographic comparison operators, so
 * each operator of a multi-criteria cost forwards to the tuple and
 * compares no member itself.
 */
struct TupleCost {
    std::tuple<int, double, double> values;  // (priority_level, distance, time)
    
    TupleCost(int priority = 0, double distance = 0, double time = 0)
        : values(priority, distance, time) {}
    
    // Create a "maximum" value for initialization
    static TupleCost max() {
        return TupleCost(
            std::numeric_limits<int>::max(),
            std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max()
        );
    }
    
    // Tuple automatically provides lexicographic comparison
    bool operator<(const TupleCost& other) const {
        return values < other.values;
    }
    
    bool operator>(const TupleCost& other) const {
        return values > other.values;
    }
    
    bool operator<=(const TupleCost& other) const {
        return values <= other.values;
    }
    
    bool operator>=(const TupleCost& other) const {
        return values >= other.values;
    }
    
    bool operator==(const TupleCost& other) const {
        return values == other.values;
    }
    
    bool operator!=(const TupleCost& other) const {
        return values != other.values;
    }
    
    TupleCost operator+(const TupleCost& other) const {
        return TupleCost(
            std::get<0>(values) + std::get<0>(other.values),
            std::get<1>(values) + std::get<1>(other.values),
            std::get<2>(values) + std::get<2>(other.values)
        );
    }
    
    TupleCost& operator+=(const TupleCost& other) {
        std::get<0>(values) += std::get<0>(other.values);
        std::get<1>(values) += std::get<1>(other.values);
        std::get<2>(values) += std::get<2>(other.values);
        return *this;
    }
    
    friend std::ostream& operator<<(std::ostream& os, const TupleCost& cost) {
        os << "(" << std::get<0>(cost.values) << ", " 
           << std::get<1>(cost.values) << ", " 
           << std::get<2>(cost.values) << ")";
        return os;
    }
};

// A node of the network. The graph tells two nodes apart by `id`, which the
// default indexer reads, so each node has a number of its own; the name is
// for printing. A hash of the name would not do: two names can share a hash,
// and the graph would then keep one vertex for both.
struct NetworkNode {
    int64_t id;
    std::string name;
};

} // namespace xmotion

// Specialize CostTraits for TupleCost
namespace xmotion {

template<>
struct CostTraits<TupleCost> {
    static TupleCost infinity() {
        return TupleCost::max();
    }
};

} // namespace xmotion

namespace xmotion {

void DemoTupleCost() {
    std::cout << "=== Network Routing with Tuple-based Cost ===\n\n";
    std::cout << "Cost priority: (1) priority level, (2) distance, (3) latency\n\n";
    
    // Create a network graph with tuple costs
    Graph<NetworkNode, TupleCost> network;
    
    // Add nodes
    const NetworkNode router_a{1, "Router_A"};
    const NetworkNode router_b{2, "Router_B"};
    const NetworkNode router_c{3, "Router_C"};
    const NetworkNode router_d{4, "Router_D"};
    const NetworkNode server{5, "Server"};
    network.AddVertex(router_a);
    network.AddVertex(router_b);
    network.AddVertex(router_c);
    network.AddVertex(router_d);
    network.AddVertex(server);
    
    // Add connections: (priority_level, distance_km, latency_ms)
    // Lower priority number = higher priority link. The costs of a path's
    // links add up element by element, so a path is ranked first by the sum
    // of its priority levels.
    
    // Premium path: A -> Server (high priority, long distance, low latency)
    network.AddEdge(router_a, server, TupleCost(1, 100, 5));
    
    // Standard path: A -> B -> Server (medium priority, medium distance, medium latency)
    network.AddEdge(router_a, router_b, TupleCost(2, 30, 10));
    network.AddEdge(router_b, server, TupleCost(2, 40, 12));
    
    // Budget path: A -> C -> D -> Server (low priority, short distance, high latency)
    network.AddEdge(router_a, router_c, TupleCost(3, 20, 15));
    network.AddEdge(router_c, router_d, TupleCost(3, 15, 20));
    network.AddEdge(router_d, server, TupleCost(3, 10, 25));
    
    // Enhanced path: A -> B -> D -> Server, shorter than Standard and slower
    network.AddEdge(router_b, router_d, TupleCost(2, 25, 8));
    
    std::cout << "Network paths:\n";
    std::cout << "- Premium: A -> Server (priority sum=1, distance=100km, latency=5ms)\n";
    std::cout << "- Standard: A -> B -> Server (priority sum=4, distance=70km, latency=22ms)\n";
    std::cout << "- Enhanced: A -> B -> D -> Server (priority sum=7, distance=65km, latency=43ms)\n";
    std::cout << "- Budget: A -> C -> D -> Server (priority sum=9, distance=45km, latency=60ms)\n\n";
    
    // Demonstrate step-by-step path finding
    std::cout << "=== Path Analysis ===\n";
    
    // Find optimal path
    auto result = Dijkstra::Search(&network, router_a, server);
    
    if (!result.empty()) {
        auto path = result;
        std::cout << "Optimal path found:\n";
        for (size_t i = 0; i < path.size(); ++i) {
            std::cout << path[i].name;
            if (i < path.size() - 1) std::cout << " -> ";
        }
        std::cout << "\n";
        
        // The cost of the path is the sum of the costs of its links
        TupleCost total_cost(0, 0, 0);
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            total_cost = total_cost + network.GetEdgeWeight(path[i], path[i + 1]);
        }
        std::cout << "Cost of the path: " << total_cost << "\n\n";
        
        std::cout << "Why this path was chosen:\n";
        std::cout << "1. The costs of a path's links add up, element by element\n";
        std::cout << "2. The sum of the priority levels is compared first (lower is better)\n";
        std::cout << "3. Among paths with the same sum, the total distance decides\n";
        std::cout << "4. Finally, the total latency is the tie-breaker\n\n";
        
        std::cout << "This demonstrates lexicographic ordering:\n";
        std::cout << "- Premium path (priority sum=1) beats all others regardless of distance/latency\n";
        std::cout << "- Without it, Standard (sum=4) would win over Enhanced (sum=7), which is shorter\n";
        std::cout << "- Budget (sum=9) is chosen only if no path has a lower sum\n";
        
    } else {
        std::cout << "No path found. This might indicate an issue with cost initialization.\n";
    }
}

void DemoTupleComparison() {
    std::cout << "\n\n=== Tuple Comparison Demonstration ===\n\n";
    
    // Create different cost combinations to show lexicographic ordering
    TupleCost cost1(1, 100, 50);  // High priority, high distance, medium latency
    TupleCost cost2(2, 10, 5);    // Low priority, low distance, low latency
    TupleCost cost3(1, 200, 100); // High priority, very high distance, high latency
    TupleCost cost4(1, 100, 25);  // High priority, high distance, low latency
    
    std::cout << "Comparing costs:\n";
    std::cout << "Cost1: " << cost1 << " (priority=1, distance=100, latency=50)\n";
    std::cout << "Cost2: " << cost2 << " (priority=2, distance=10, latency=5)\n";
    std::cout << "Cost3: " << cost3 << " (priority=1, distance=200, latency=100)\n";
    std::cout << "Cost4: " << cost4 << " (priority=1, distance=100, latency=25)\n\n";
    
    std::cout << "Lexicographic comparison results:\n";
    std::cout << "Cost1 < Cost2: " << (cost1 < cost2) << " (priority 1 vs 2 - true)\n";
    std::cout << "Cost1 < Cost3: " << (cost1 < cost3) << " (same priority, distance 100 vs 200 - true)\n";
    std::cout << "Cost1 < Cost4: " << (cost1 < cost4) << " (same priority & distance, latency 50 vs 25 - false)\n";
    std::cout << "Cost4 < Cost1: " << (cost4 < cost1) << " (same priority & distance, latency 25 vs 50 - true)\n\n";
    
    std::cout << "Key insight: Each criterion is only considered if all higher-priority criteria are equal.\n";
}

} // namespace xmotion

int main() {
    xmotion::DemoTupleCost();
    xmotion::DemoTupleComparison();
    
    std::cout << "\n=== Tuple-based Cost Benefits ===\n";
    std::cout << "1. std::tuple provides automatic lexicographic comparison\n";
    std::cout << "2. Each comparison operator is one line that forwards to the tuple\n";
    std::cout << "3. Easy to extend with additional criteria (just add to tuple)\n";
    std::cout << "4. Type-safe with compile-time checking\n";
    std::cout << "5. Clear semantic meaning through tuple element positions\n";
    std::cout << "6. Works seamlessly with STL algorithms and containers\n";
    
    return 0;
}
