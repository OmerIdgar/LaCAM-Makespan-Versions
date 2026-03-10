#include "../include/lacam2.hpp"

Solution solve(const Instance& ins, std::string& additional_info,
               const int verbose, const Deadline* deadline, std::mt19937* MT,
               const Objective objective, const float restart_rate)
{
  auto planner = Planner(&ins, INT_MAX, deadline, MT, verbose, objective,
                         restart_rate, nullptr);
  return planner.solve(additional_info);
}
