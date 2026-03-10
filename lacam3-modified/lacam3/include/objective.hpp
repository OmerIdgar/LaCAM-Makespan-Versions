#pragma once

#include "utils.hpp"

// objective function
enum Objective { OBJ_NONE, OBJ_MAKESPAN, OBJ_SUM_OF_COSTS };
std::ostream &operator<<(std::ostream &os, const Objective objective);