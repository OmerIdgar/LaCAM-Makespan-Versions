#include "../include/heuristic.hpp"

#include "../include/planner.hpp"


Heuristic::Heuristic(const Instance *_ins, DistTable *_D,
                     const Objective _objective)
    : ins(_ins), D(_D), objective(_objective)
{
}

int Heuristic::get(const Config &Q)
{
  auto cost = 0;
  if (objective == OBJ_MAKESPAN) {
    for (size_t i = 0; i < ins->N; ++i) cost = std::max(cost, D->get(i, Q[i]));
  } else if (objective == OBJ_SUM_OF_COSTS) {
    for (size_t i = 0; i < ins->N; ++i) cost += D->get(i, Q[i]);
  }
  return cost;
}
