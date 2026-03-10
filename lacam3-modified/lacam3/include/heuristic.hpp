/*
 * heuristic definition
 */

#pragma once
#include "dist_table.hpp"
#include "graph.hpp"
#include "instance.hpp"
#include "objective.hpp"

struct Heuristic {
  const Instance *ins;
  DistTable *D;
  const Objective objective;

  Heuristic(const Instance *_ins, DistTable *_D, const Objective _objective);
  int get(const Config &C);
};
