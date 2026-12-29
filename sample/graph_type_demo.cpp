/*
 * graph_type_demo.cpp
 *
 *  Created on: Mar 30, 2016
 *      Author: rdu
 *
 *  Description: demo on how to create different types of graphs.
 *
 */

// standard library
#include <iostream>
#include <memory>
#include <vector>

// user
#include "example_state.hpp"
#include "graph/graph.hpp"

using namespace xmotion;

void ValueTypeGraphDemo();
void PointerTypeGraphDemo();

void SharedPtrTypeGraphDemo() {
  std::vector<std::shared_ptr<ExampleState>> nodes;

  // create nodes
  for (int i = 0; i < 9; i++) {
    nodes.push_back(std::make_shared<ExampleState>(i));
  }

  // create a graph
  Graph<std::shared_ptr<ExampleState>> graph_sharedptr;

  graph_sharedptr.AddEdge(nodes[0], nodes[1], 1.0);
  graph_sharedptr.AddEdge(nodes[0], nodes[3], 1.5);
  graph_sharedptr.AddEdge(nodes[1], nodes[0], 2.0);
  graph_sharedptr.AddEdge(nodes[1], nodes[4], 2.5);
  graph_sharedptr.AddEdge(nodes[1], nodes[2], 1.0);
  graph_sharedptr.AddEdge(nodes[2], nodes[1], 1.5);
  graph_sharedptr.AddEdge(nodes[2], nodes[5], 2.0);
  graph_sharedptr.AddEdge(nodes[3], nodes[0], 2.5);
  graph_sharedptr.AddEdge(nodes[3], nodes[4], 2.5);
  graph_sharedptr.AddEdge(nodes[4], nodes[1], 2.5);
  graph_sharedptr.AddEdge(nodes[4], nodes[3], 2.5);
  graph_sharedptr.AddEdge(nodes[4], nodes[5], 2.5);
  graph_sharedptr.AddEdge(nodes[5], nodes[2], 2.5);
  graph_sharedptr.AddEdge(nodes[5], nodes[4], 2.5);
  graph_sharedptr.AddEdge(nodes[5], nodes[8], 2.5);
  graph_sharedptr.AddEdge(nodes[7], nodes[4], 2.5);
  graph_sharedptr.AddEdge(nodes[7], nodes[8], 2.5);
  graph_sharedptr.AddEdge(nodes[8], nodes[5], 2.5);
  graph_sharedptr.AddEdge(nodes[8], nodes[7], 2.5);

  auto all_edges = graph_sharedptr.GetAllEdges();
  for (auto &e : all_edges) std::cout << "Edge: src - " << e->GetSource()->vertex_id << " , dst - " << e->GetDestination()->vertex_id << " , cost - " << e->GetCost() << std::endl;

  // no need to deallocate memory: the graph holds copies of the pointers,
  // which share the states with this function
}

void ValueTypeGraphDemo() {
  std::vector<ExampleState> nodes;

  // create nodes
  for (int i = 0; i < 9; i++) {
    nodes.push_back(ExampleState(i));
  }

  // create a graph
  Graph<ExampleState> graph_val;

  graph_val.AddEdge(nodes[0], nodes[1], 1.0);
  graph_val.AddEdge(nodes[0], nodes[3], 1.5);
  graph_val.AddEdge(nodes[1], nodes[0], 2.0);
  graph_val.AddEdge(nodes[1], nodes[4], 2.5);
  graph_val.AddEdge(nodes[1], nodes[2], 1.0);
  graph_val.AddEdge(nodes[2], nodes[1], 1.5);
  graph_val.AddEdge(nodes[2], nodes[5], 2.0);
  graph_val.AddEdge(nodes[3], nodes[0], 2.5);
  graph_val.AddEdge(nodes[3], nodes[4], 2.5);
  graph_val.AddEdge(nodes[4], nodes[1], 2.5);
  graph_val.AddEdge(nodes[4], nodes[3], 2.5);
  graph_val.AddEdge(nodes[4], nodes[5], 2.5);
  graph_val.AddEdge(nodes[5], nodes[2], 2.5);
  graph_val.AddEdge(nodes[5], nodes[4], 2.5);
  graph_val.AddEdge(nodes[5], nodes[8], 2.5);
  graph_val.AddEdge(nodes[7], nodes[4], 2.5);
  graph_val.AddEdge(nodes[7], nodes[8], 2.5);
  graph_val.AddEdge(nodes[8], nodes[5], 2.5);
  graph_val.AddEdge(nodes[8], nodes[7], 2.5);

  auto all_edges = graph_val.GetAllEdges();
  for (auto &e : all_edges) std::cout << "Edge: src - " << e->GetSource()->vertex_id << " , dst - " << e->GetDestination()->vertex_id << " , cost - " << e->GetCost() << std::endl;

  // no need to deallocate memory, all data structures are copied to graph
}

void PointerTypeGraphDemo() {
  std::vector<ExampleState *> nodes;

  // create nodes
  for (int i = 0; i < 9; i++) {
    nodes.push_back(new ExampleState(i));
  }

  // create a graph
  Graph<ExampleState *> graph_ptr;

  graph_ptr.AddEdge(nodes[0], nodes[1], 1.0);
  graph_ptr.AddEdge(nodes[0], nodes[3], 1.5);
  graph_ptr.AddEdge(nodes[1], nodes[0], 2.0);
  graph_ptr.AddEdge(nodes[1], nodes[4], 2.5);
  graph_ptr.AddEdge(nodes[1], nodes[2], 1.0);
  graph_ptr.AddEdge(nodes[2], nodes[1], 1.5);
  graph_ptr.AddEdge(nodes[2], nodes[5], 2.0);
  graph_ptr.AddEdge(nodes[3], nodes[0], 2.5);
  graph_ptr.AddEdge(nodes[3], nodes[4], 2.5);
  graph_ptr.AddEdge(nodes[4], nodes[1], 2.5);
  graph_ptr.AddEdge(nodes[4], nodes[3], 2.5);
  graph_ptr.AddEdge(nodes[4], nodes[5], 2.5);
  graph_ptr.AddEdge(nodes[5], nodes[2], 2.5);
  graph_ptr.AddEdge(nodes[5], nodes[4], 2.5);
  graph_ptr.AddEdge(nodes[5], nodes[8], 2.5);
  graph_ptr.AddEdge(nodes[7], nodes[4], 2.5);
  graph_ptr.AddEdge(nodes[7], nodes[8], 2.5);
  graph_ptr.AddEdge(nodes[8], nodes[5], 2.5);
  graph_ptr.AddEdge(nodes[8], nodes[7], 2.5);

  auto all_edges = graph_ptr.GetAllEdges();
  for (auto &e : all_edges) std::cout << "Edge: src - " << e->GetSource()->vertex_id << " , dst - " << e->GetDestination()->vertex_id << " , cost - " << e->GetCost() << std::endl;

  // need to delete all nodes, the graph only maintains pointers to these nodes
  for (auto e : nodes) delete e;
}

int main() {
  std::cout << "\n------------- value type graph -------------\n" << std::endl;
  ValueTypeGraphDemo();

  std::cout << "\n------------- pointer type graph -------------\n"
            << std::endl;
  PointerTypeGraphDemo();

  std::cout << "\n------------- shared pointer type graph -------------\n"
            << std::endl;
  SharedPtrTypeGraphDemo();

  return 0;
}
