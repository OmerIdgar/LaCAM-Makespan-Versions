#include "../include/lacam.hpp"

Solution solve(const Instance &ins, int verbose, const Deadline *deadline,
               int seed)
{
  info(1, verbose, deadline, "pre-processing");
  auto planner = Planner(&ins, INT_MAX, verbose, deadline,
                         Objective::OBJ_SUM_OF_COSTS, seed, 0, nullptr);
  return planner.solve();
}
