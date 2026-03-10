#include "../include/objective.hpp"

std::ostream &operator<<(std::ostream &os, const Objective obj)
{
  if (obj == OBJ_MAKESPAN) {
    os << "makespan";
  } else if (obj == OBJ_SUM_OF_COSTS) {
    os << "sum of costs";
  }
  return os;
}