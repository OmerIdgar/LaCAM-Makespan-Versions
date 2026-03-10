/*
 * high-level node of LaCAM
 */

#pragma once
#include <map>
#include <queue>
#include <set>
#include <vector>

#include "dist_table.hpp"
#include "lnode.hpp"

// high-level search node
struct HNode;
struct CompareHNodePointers {  // for determinism
  bool operator()(const HNode *lhs, const HNode *rhs) const;
};

struct HNode {
  static int GEN_COUNT;
  static int EXP_COUNT;
  static int PRUNED_COUNT;
  static int GEN_ACCEPTED_COUNT;

  static std::map<int, int> GEN_HIST;           // f → # generated
  static std::map<int, int> EXP_HIST;           // f → # expanded
  static std::map<int, int> PRUNED_HIST;        // f → # pruned
  static std::map<int, int> GEN_ACCEPTED_HIST;  // f → # generated and accepted

  const Config C;
  HNode *parent;
  std::set<HNode *, CompareHNodePointers> neighbor;

  // value
  int g;
  int h;
  int f;

  // for low-level search
  std::vector<float> priorities;
  std::vector<int> order;
  std::queue<LNode *> search_tree;

  HNode(Config _C, DistTable *D, HNode *_parent = nullptr, int _g = 0,
        int _h = 0);
  ~HNode();

  LNode *get_next_lowlevel_node(std::mt19937 &MT);
};
using HNodes = std::vector<HNode *>;

std::ostream &operator<<(std::ostream &os, const HNode *H);
