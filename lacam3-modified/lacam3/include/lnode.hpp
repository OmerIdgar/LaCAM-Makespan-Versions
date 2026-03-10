/*
 * low-level node of LaCAM
 */

#pragma once
#include <map>
#include <vector>

#include "graph.hpp"

// low-level search node
struct LNode {
  static int GEN_COUNT;
  static int EXP_COUNT;
  static std::map<int, int> GEN_HIST;  // parent f → # generated
  static std::map<int, int> EXP_HIST;  // parent f → # expanded

  std::vector<int> who;
  Vertices where;
  const int depth;
  LNode();
  LNode(LNode *parent, int i, Vertex *v);  // who and where
  ~LNode();
};
