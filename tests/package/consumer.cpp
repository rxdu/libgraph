// Finds one path, to show that the include path of the target reaches a
// consumer. Returns 0 when the path is the one expected.
#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

int main() {
    xmotion::Graph<int> graph;
    graph.AddEdge(1, 2, 1.0);
    graph.AddEdge(2, 3, 1.0);
    const auto path = xmotion::Dijkstra::Search(graph, 1, 3);
    return path.size() == 3 ? 0 : 1;
}
