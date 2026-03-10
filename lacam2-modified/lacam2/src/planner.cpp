#include "../include/planner.hpp"

#include <algorithm>
#include <atomic>
#include <iostream>
#include <map>
#include <memory>
#include <numeric>


int LNode::GEN_COUNT = 0;
int LNode::EXP_COUNT = 0;

std::map<int, int> LNode::GEN_HIST;
std::map<int, int> LNode::EXP_HIST;

LNode::LNode(LNode* parent, uint i, Vertex* v)
    : who(), where(), depth(parent == nullptr ? 0 : parent->depth + 1)
{
  if (parent != nullptr) {
    ++GEN_COUNT;

    who = parent->who;
    who.push_back(i);
    where = parent->where;
    where.push_back(v);
  }
}

int HNode::GEN_COUNT = 0;
int HNode::PRUNED_COUNT = 0;
int HNode::EXP_COUNT = 0;
int HNode::GEN_ACCEPTED_COUNT = 0;

std::map<int, int> HNode::GEN_HIST;
std::map<int, int> HNode::EXP_HIST;
std::map<int, int> HNode::PRUNED_HIST;
std::map<int, int> HNode::GEN_ACCEPTED_HIST;

// for high-level
HNode::HNode(const Config& _C, DistTable& D, HNode* _parent, const uint _g,
             const uint _h)
    : C(_C),
      parent(_parent),
      neighbor(),
      g(_g),
      h(_h),
      f(g + h),
      priorities(C.size()),
      order(C.size(), 0),
      search_tree(std::queue<LNode*>())
{
  ++GEN_COUNT;
  ++GEN_HIST[f];

  search_tree.push(new LNode());
  const auto N = C.size();

  // update neighbor
  if (parent != nullptr) parent->neighbor.insert(this);

  // set priorities
  if (parent == nullptr) {
    // initialize
    for (uint i = 0; i < N; ++i) priorities[i] = (float)D.get(i, C[i]) / N;
  } else {
    // dynamic priorities, akin to PIBT
    for (size_t i = 0; i < N; ++i) {
      if (D.get(i, C[i]) != 0) {
        priorities[i] = parent->priorities[i] + 1;
      } else {
        priorities[i] = parent->priorities[i] - (int)parent->priorities[i];
      }
    }
  }

  // set order
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
            [&](uint i, uint j) { return priorities[i] > priorities[j]; });
}

HNode::~HNode()
{
  while (!search_tree.empty()) {
    delete search_tree.front();
    search_tree.pop();
  }
}

Planner::Planner(const Instance* _ins, int _bound, const Deadline* _deadline,
                 std::mt19937* _MT, const int _verbose,
                 const Objective _objective, const float _restart_rate,
                 int* _min_next_bound,
                 std::shared_ptr<std::atomic<bool>> _stop_flag)
    : ins(_ins),
      deadline(_deadline),
      MT(_MT),
      verbose(_verbose),
      objective(_objective),
      RESTART_RATE(_restart_rate),
      N(ins->N),
      V_size(ins->G.size()),
      D(DistTable(ins)),
      search_iteration(0),
      time_initial_solution(-1),
      cost_initial_solution(-1),
      C_next(N),
      tie_breakers(V_size, 0),
      A(N, nullptr),
      occupied_now(V_size, nullptr),
      occupied_next(V_size, nullptr),
      bound(_bound),
      OPEN(),
      H_goal(nullptr),
      min_next_bound(_min_next_bound),  // Initialize the pointer
      stop_flag(_stop_flag ? _stop_flag
                           : std::make_shared<std::atomic<bool>>(false)),
      f_root(INT_MAX)
{
}

Planner::~Planner() {}

Solution Planner::solve(std::string& additional_info)
{
  solver_info(1, "start search");

  // setup agents
  for (auto i = 0; i < N; ++i) A[i] = new Agent(i);

  // setup search
  // auto OPEN = std::stack<HNode*>();
  auto EXPLORED = std::unordered_map<Config, HNode*, ConfigHasher>();
  // insert initial node, 'H': high-level node
  auto H_init = new HNode(ins->starts, D, nullptr, 0, get_h_value(ins->starts));
  OPEN.push(H_init);
  EXPLORED[H_init->C] = H_init;
  // record f_root for optimality certificate (DFS/A*)
  f_root = H_init->f;

  std::vector<Config> solution;
  auto C_new = Config(N, nullptr);  // for new configuration
  // HNode* H_goal = nullptr;          // to store goal node

  // DFS
  while (!OPEN.empty() && !is_expired(deadline) &&
         !(stop_flag && stop_flag->load())) {
    search_iteration += 1;

    // do not pop here!
    auto H = OPEN.top();  // high-level node

    // low-level search end
    if (H->search_tree.empty()) {
      ++HNode::EXP_COUNT;
      ++HNode::EXP_HIST[H->f];
      OPEN.pop();
      continue;
    }

    // check lower bounds
    if (H_goal != nullptr && H->f >= H_goal->f) {
      ++HNode::PRUNED_COUNT;
      ++HNode::PRUNED_HIST[H->f];
      OPEN.pop();
      continue;
    }

    // check goal condition
    if (H_goal == nullptr && is_same_config(H->C, ins->goals)) {
      time_initial_solution = elapsed_ms(deadline);
      cost_initial_solution = H->g;
      H_goal = H;
      solver_info(1, "found solution, cost: ", H->g);
      if (bound != INT_MAX) {
        while (!OPEN.empty()) {
          OPEN.pop();
        }  // for indicating optimal solution on ID
        break;
      } else if (objective == OBJ_NONE) {
        break;
      }
      continue;
    } else if (is_same_config(H->C, ins->goals)) {
      if (H->f == f_root) {
        H_goal = H;
        if (stop_flag) stop_flag->store(true);
        while (!OPEN.empty()) {
          OPEN.pop();
        }
        break;
      }
    }

    // create successors at the low-level search
    auto L = H->search_tree.front();
    ++LNode::EXP_COUNT;
    ++LNode::EXP_HIST[H->f];

    H->search_tree.pop();
    expand_lowlevel_tree(H, L);

    // create successors at the high-level search
    const auto res = get_new_config(H, L);
    delete L;  // free
    if (!res) continue;

    // create new configuration
    for (auto a : A) C_new[a->id] = a->v_next;

    // check explored list
    const auto iter = EXPLORED.find(C_new);
    if (iter != EXPLORED.end()) {
      // case found
      rewrite(H, iter->second, H_goal, OPEN);
      // re-insert or random-restart
      auto H_insert = (MT != nullptr && get_random_float(MT) >= RESTART_RATE)
                          ? iter->second
                          : H_init;
      if ((H_goal == nullptr || H_insert->f < H_goal->f) &&
          !(stop_flag && stop_flag->load())) {
        OPEN.push(H_insert);
      }
    } else {
      // insert new search node
      const auto H_new = new HNode(
          C_new, D, H, H->g + get_edge_cost(H->C, C_new), get_h_value(C_new));
      if (H_new->f <= bound) {
        ++HNode::GEN_ACCEPTED_COUNT;
        ++HNode::GEN_ACCEPTED_HIST[H_new->f];
        EXPLORED[H_new->C] = H_new;
        if ((H_goal == nullptr || H_new->f < H_goal->f) &&
            !(stop_flag && stop_flag->load())) {
          OPEN.push(H_new);
        }
      } else if (min_next_bound != nullptr) {
        *min_next_bound = std::min(*min_next_bound, H_new->f);
      }
    }
  }

  // backtrack
  if (H_goal != nullptr) {
    auto H = H_goal;
    while (H != nullptr) {
      solution.push_back(H->C);
      H = H->parent;
    }
    std::reverse(solution.begin(), solution.end());
  }

  // solved status (treat f==f_root as optimal as well)
  const bool solved_optimally =
      (H_goal != nullptr) && (OPEN.empty() || H_goal->f == f_root);

  std::string solved_status;
  if (solved_optimally) {
    solver_info(1, "solved optimally, objective: ", objective);
    solved_status = "solved optimally";
  } else if (H_goal != nullptr) {
    solver_info(1, "solved sub-optimally, objective: ", objective);
    solved_status = "solved sub-optimally";
  } else if (OPEN.empty()) {
    solver_info(1, "no solution");
    solved_status = "no solution";
  } else {
    solver_info(1, "timeout");
    solved_status = "timeout";
  }

  // logging
  additional_info += "solved_status=" + solved_status + "\n";
  additional_info += "objective=" + std::to_string(objective) + "\n";
  additional_info +=
      "comp_time_initial_solution=" + std::to_string(time_initial_solution) +
      "\n";
  additional_info +=
      "cost_initial_solution=" + std::to_string(cost_initial_solution) + "\n";
  additional_info +=
      "search_iteration=" + std::to_string(search_iteration) + "\n";
  additional_info +=
      "num_high_level_node=" + std::to_string(HNode::GEN_COUNT) + "\n";
  additional_info +=
      "num_low_level_node=" + std::to_string(LNode::GEN_COUNT) + "\n";
  additional_info +=
      "num_exp_high_level_node=" + std::to_string(HNode::EXP_COUNT) + "\n";
  additional_info +=
      "num_exp_low_level_node=" + std::to_string(LNode::EXP_COUNT) + "\n";
  additional_info +=
      "num_pruned_high_level_node=" + std::to_string(HNode::PRUNED_COUNT) +
      "\n";
  additional_info += "num_generated_and_accepted_high_level_node=" +
                     std::to_string(HNode::GEN_ACCEPTED_COUNT) + "\n";
  additional_info += "bound=" + std::to_string(bound) + "\n";
  additional_info += "num_node_gen=" + std::to_string(EXPLORED.size()) + "\n";

  // ——— dump the accumulative f‐value histograms ———
  // HNode histograms
  additional_info +=
      get_accumulative_histogram(HNode::GEN_HIST, "hnode_gen_hist");
  additional_info +=
      get_accumulative_histogram(HNode::EXP_HIST, "hnode_exp_hist");
  additional_info +=
      get_accumulative_histogram(HNode::PRUNED_HIST, "hnode_pruned_hist");
  additional_info += get_accumulative_histogram(HNode::GEN_ACCEPTED_HIST,
                                                "hnode_gen_accepted_hist");

  // LNode histograms
  additional_info +=
      get_accumulative_histogram(LNode::GEN_HIST, "lnode_gen_hist");
  additional_info +=
      get_accumulative_histogram(LNode::EXP_HIST, "lnode_exp_hist");

  // Merged histogram: HNode EXP + PRUNED
  auto hnode_exp_pruned_merged =
      merge_histograms(HNode::EXP_HIST, HNode::PRUNED_HIST);
  additional_info += get_accumulative_histogram(hnode_exp_pruned_merged,
                                                "hnode_exp_pruned_hist");

  // ——— if optimal, compute <, =, > counts for all histograms ———
  if (solved_optimally) {
    int cstar = H_goal->f;

    // Analysis for all histograms
    add_f_analysis(HNode::GEN_HIST, "hnode_gen", cstar, additional_info);
    add_f_analysis(HNode::EXP_HIST, "hnode_exp", cstar, additional_info);
    add_f_analysis(HNode::PRUNED_HIST, "hnode_pruned", cstar, additional_info);
    add_f_analysis(HNode::GEN_ACCEPTED_HIST, "hnode_gen_accepted", cstar,
                   additional_info);
    add_f_analysis(LNode::GEN_HIST, "lnode_gen", cstar, additional_info);
    add_f_analysis(LNode::EXP_HIST, "lnode_exp", cstar, additional_info);
    add_f_analysis(hnode_exp_pruned_merged, "hnode_exp_pruned", cstar,
                   additional_info);
  }

  // memory management
  for (auto a : A) delete a;
  for (auto itr : EXPLORED) delete itr.second;

  return solution;
}

void Planner::rewrite(HNode* H_from, HNode* H_to, HNode* H_goal,
                      std::stack<HNode*>& OPEN)
{
  if (stop_flag && stop_flag->load()) return;

  // update neighbors
  H_from->neighbor.insert(H_to);

  // Dijkstra update
  std::queue<HNode*> Q({H_from});  // queue is sufficient
  while (!Q.empty()) {
    if (stop_flag && stop_flag->load()) return;

    auto n_from = Q.front();
    Q.pop();
    for (auto n_to : n_from->neighbor) {
      auto g_val = n_from->g + get_edge_cost(n_from->C, n_to->C);
      if (g_val < n_to->g) {
        if (n_to == H_goal)
          solver_info(1, "cost update: ", n_to->g, " -> ", g_val);
        n_to->g = g_val;
        n_to->f = n_to->g + n_to->h;
        n_to->parent = n_from;

        // if we just improved GOAL to f_root ⇒ certify optimal and stop
        if (n_to == H_goal && H_goal->f == f_root) {
          if (stop_flag) stop_flag->store(true);
          while (!OPEN.empty()) OPEN.pop();
          return;
        }

        Q.push(n_to);
        if (H_goal != nullptr && n_to->f < H_goal->f) OPEN.push(n_to);
      }
    }
  }
}

uint Planner::get_edge_cost(const Config& C1, const Config& C2)
{
  if (objective == OBJ_SUM_OF_LOSS) {
    uint cost = 0;
    for (uint i = 0; i < N; ++i) {
      if (C1[i] != ins->goals[i] || C2[i] != ins->goals[i]) {
        cost += 1;
      }
    }
    return cost;
  }

  // default: makespan
  return 1;
}

uint Planner::get_edge_cost(HNode* H_from, HNode* H_to)
{
  return get_edge_cost(H_from->C, H_to->C);
}

uint Planner::get_h_value(const Config& C)
{
  uint cost = 0;
  if (objective == OBJ_MAKESPAN) {
    for (auto i = 0; i < N; ++i) cost = std::max(cost, D.get(i, C[i]));
  } else if (objective == OBJ_SUM_OF_LOSS) {
    for (auto i = 0; i < N; ++i) cost += D.get(i, C[i]);
  }
  return cost;
}

void Planner::expand_lowlevel_tree(HNode* H, LNode* L)
{
  if (L->depth >= N) return;
  const auto i = H->order[L->depth];
  auto C = H->C[i]->neighbor;
  C.push_back(H->C[i]);
  // randomize
  if (MT != nullptr) std::shuffle(C.begin(), C.end(), *MT);
  // insert
  for (auto v : C) {
    // record low-level generation keyed by this->f
    ++LNode::GEN_HIST[H->f];
    H->search_tree.push(new LNode(L, i, v));
  }
}

bool Planner::get_new_config(HNode* H, LNode* L)
{
  // setup cache
  for (auto a : A) {
    // clear previous cache
    if (a->v_now != nullptr && occupied_now[a->v_now->id] == a) {
      occupied_now[a->v_now->id] = nullptr;
    }
    if (a->v_next != nullptr) {
      occupied_next[a->v_next->id] = nullptr;
      a->v_next = nullptr;
    }

    // set occupied now
    a->v_now = H->C[a->id];
    occupied_now[a->v_now->id] = a;
  }

  // add constraints
  for (uint k = 0; k < L->depth; ++k) {
    const auto i = L->who[k];        // agent
    const auto l = L->where[k]->id;  // loc

    // check vertex collision
    if (occupied_next[l] != nullptr) return false;
    // check swap collision
    auto l_pre = H->C[i]->id;
    if (occupied_next[l_pre] != nullptr && occupied_now[l] != nullptr &&
        occupied_next[l_pre]->id == occupied_now[l]->id)
      return false;

    // set occupied_next
    A[i]->v_next = L->where[k];
    occupied_next[l] = A[i];
  }

  // perform PIBT
  for (auto k : H->order) {
    auto a = A[k];
    if (a->v_next == nullptr && !funcPIBT(a)) return false;  // planning failure
  }
  return true;
}

bool Planner::funcPIBT(Agent* ai)
{
  const auto i = ai->id;
  const auto K = ai->v_now->neighbor.size();

  // get candidates for next locations
  for (auto k = 0; k < K; ++k) {
    auto u = ai->v_now->neighbor[k];
    C_next[i][k] = u;
    if (MT != nullptr)
      tie_breakers[u->id] = get_random_float(MT);  // set tie-breaker
  }
  C_next[i][K] = ai->v_now;

  // sort
  std::sort(C_next[i].begin(), C_next[i].begin() + K + 1,
            [&](Vertex* const v, Vertex* const u) {
              return D.get(i, v) + tie_breakers[v->id] <
                     D.get(i, u) + tie_breakers[u->id];
            });

  Agent* swap_agent = swap_possible_and_required(ai);
  if (swap_agent != nullptr)
    std::reverse(C_next[i].begin(), C_next[i].begin() + K + 1);

  // main operation
  for (auto k = 0; k < K + 1; ++k) {
    auto u = C_next[i][k];

    // avoid vertex conflicts
    if (occupied_next[u->id] != nullptr) continue;

    auto& ak = occupied_now[u->id];

    // avoid swap conflicts
    if (ak != nullptr && ak->v_next == ai->v_now) continue;

    // reserve next location
    occupied_next[u->id] = ai;
    ai->v_next = u;

    // priority inheritance
    if (ak != nullptr && ak != ai && ak->v_next == nullptr && !funcPIBT(ak))
      continue;

    // success to plan next one step
    // pull swap_agent when applicable
    if (k == 0 && swap_agent != nullptr && swap_agent->v_next == nullptr &&
        occupied_next[ai->v_now->id] == nullptr) {
      swap_agent->v_next = ai->v_now;
      occupied_next[swap_agent->v_next->id] = swap_agent;
    }
    return true;
  }

  // failed to secure node
  occupied_next[ai->v_now->id] = ai;
  ai->v_next = ai->v_now;
  return false;
}

Agent* Planner::swap_possible_and_required(Agent* ai)
{
  const auto i = ai->id;
  // ai wanna stay at v_now -> no need to swap
  if (C_next[i][0] == ai->v_now) return nullptr;

  // usual swap situation, c.f., case-a, b
  auto aj = occupied_now[C_next[i][0]->id];
  if (aj != nullptr && aj->v_next == nullptr &&
      is_swap_required(ai->id, aj->id, ai->v_now, aj->v_now) &&
      is_swap_possible(aj->v_now, ai->v_now)) {
    return aj;
  }

  // for clear operation, c.f., case-c
  for (auto u : ai->v_now->neighbor) {
    auto ak = occupied_now[u->id];
    if (ak == nullptr || C_next[i][0] == ak->v_now) continue;
    if (is_swap_required(ak->id, ai->id, ai->v_now, C_next[i][0]) &&
        is_swap_possible(C_next[i][0], ai->v_now)) {
      return ak;
    }
  }

  return nullptr;
}

// simulate whether the swap is required
bool Planner::is_swap_required(const uint pusher, const uint puller,
                               Vertex* v_pusher_origin, Vertex* v_puller_origin)
{
  auto v_pusher = v_pusher_origin;
  auto v_puller = v_puller_origin;
  Vertex* tmp = nullptr;
  while (D.get(pusher, v_puller) < D.get(pusher, v_pusher)) {
    auto n = v_puller->neighbor.size();
    // remove agents who need not to move
    for (auto u : v_puller->neighbor) {
      auto a = occupied_now[u->id];
      if (u == v_pusher ||
          (u->neighbor.size() == 1 && a != nullptr && ins->goals[a->id] == u)) {
        --n;
      } else {
        tmp = u;
      }
    }
    if (n >= 2) return false;  // able to swap
    if (n <= 0) break;
    v_pusher = v_puller;
    v_puller = tmp;
  }

  // judge based on distance
  return (D.get(puller, v_pusher) < D.get(puller, v_puller)) &&
         (D.get(pusher, v_pusher) == 0 ||
          D.get(pusher, v_puller) < D.get(pusher, v_pusher));
}

// simulate whether the swap is possible
bool Planner::is_swap_possible(Vertex* v_pusher_origin, Vertex* v_puller_origin)
{
  auto v_pusher = v_pusher_origin;
  auto v_puller = v_puller_origin;
  Vertex* tmp = nullptr;
  while (v_puller != v_pusher_origin) {  // avoid loop
    auto n = v_puller->neighbor.size();  // count #(possible locations) to pull
    for (auto u : v_puller->neighbor) {
      auto a = occupied_now[u->id];
      if (u == v_pusher ||
          (u->neighbor.size() == 1 && a != nullptr && ins->goals[a->id] == u)) {
        --n;  // pull-impossible with u
      } else {
        tmp = u;  // pull-possible with u
      }
    }
    if (n >= 2) return true;  // able to swap
    if (n <= 0) return false;
    v_pusher = v_puller;
    v_puller = tmp;
  }
  return false;
}

std::string Planner::get_accumulative_histogram(const std::map<int, int>& hist,
                                                const std::string& name)
{
  std::string result = "\n" + name + "={";

  // Copy keys in order from histogram
  std::vector<std::pair<int, int>> bounds(hist.begin(), hist.end());

  // Walk backward and accumulate
  int acc = 0;
  for (auto it = bounds.rbegin(); it != bounds.rend(); ++it) {
    acc += it->second;
    it->second = acc;
  }

  // Print in original order with accumulative values
  bool first = true;
  for (auto& p : bounds) {
    if (!first) result += ",";
    first = false;
    result += std::to_string(p.first) + ":" + std::to_string(p.second);
  }

  result += "}";
  return result;
}

std::map<int, int> Planner::merge_histograms(const std::map<int, int>& hist1,
                                             const std::map<int, int>& hist2)
{
  std::map<int, int> merged = hist1;
  for (const auto& p : hist2) {
    merged[p.first] += p.second;
  }
  return merged;
}

void Planner::add_f_analysis(const std::map<int, int>& hist,
                             const std::string& name, int cstar,
                             std::string& additional_info)
{
  int less = 0, equal = 0, greater = 0;
  for (const auto& p : hist) {
    if (p.first < cstar)
      less += p.second;
    else if (p.first == cstar)
      equal += p.second;
    else
      greater += p.second;
  }
  additional_info +=
      "\n" + name + "_f<" + std::to_string(cstar) + "=" + std::to_string(less);
  additional_info +=
      "\n" + name + "_f=" + std::to_string(cstar) + "=" + std::to_string(equal);
  additional_info += "\n" + name + "_f>" + std::to_string(cstar) + "=" +
                     std::to_string(greater);
}

std::ostream& operator<<(std::ostream& os, const Objective obj)
{
  if (obj == OBJ_NONE) {
    os << "none";
  } else if (obj == OBJ_MAKESPAN) {
    os << "makespan";
  } else if (obj == OBJ_SUM_OF_LOSS) {
    os << "sum_of_loss";
  }
  return os;
}
