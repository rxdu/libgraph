// Finds one path, to show that the include path of the target reaches a
// consumer. Returns 0 when the path is the one expected.
#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

// The library leaves the project's language standard and definitions alone.
// CMakeLists.txt asks for C++11.
#if defined(__GNUC__) && __cplusplus != 201103L
#error "the library changed the C++ standard of this project"
#endif
#ifdef MINIMAL_PRINTOUT
#error "the library defined MINIMAL_PRINTOUT for this project"
#endif

int main() {
    xmotion::Graph<int> graph;
    graph.AddEdge(1, 2, 1.0);
    graph.AddEdge(2, 3, 1.0);
    const auto path = xmotion::Dijkstra::Search(graph, 1, 3);
    return path.size() == 3 ? 0 : 1;
}
