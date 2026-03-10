#include "../include/planner.hpp"

#include <algorithm>
#include <atomic>
#include <iostream>
#include <memory>

bool Planner::FLG_SWAP = true;
bool Planner::FLG_STAR = true;
bool Planner::FLG_MULTI_THREAD = true;
int Planner::SCATTER_MARGIN = 10;
int Planner::PIBT_NUM = 10;
bool Planner::FLG_REFINER = true;
int Planner::REFINER_NUM = 4;
bool Planner::FLG_SCATTER = true;
float Planner::RANDOM_INSERT_PROB1 = 0.1;
float Planner::RANDOM_INSERT_PROB2 = 0.01;
bool Planner::FLG_RANDOM_INSERT_INIT_NODE = false;
float Planner::RECURSIVE_RATE = 0.2;
double Planner::RECURSIVE_TIME_LIMIT = 1000;

std::string Planner::MSG;
int Planner::CHECKPOINTS_DURATION = 5000;
constexpr int CHECKPOINTS_NIL = -1;

constexpr auto TIME_ZERO = std::chrono::seconds(0);

Planner::Planner(const Instance *_ins, int _bound, int _verbose,
                 const Deadline *_deadline, const Objective _objective,
                 int _seed, int _depth, DistTable *_D, int *_min_next_bound,
                 std::shared_ptr<std::atomic<bool>> _stop_flag)
    : ins(_ins),
      deadline(_deadline),
      seed(_seed),
      MT(std::mt19937(seed)),
      verbose(_verbose),
      depth(_depth),
      N(ins->N),
      V_size(ins->G->size()),
      D((_D == nullptr) ? new DistTable(ins) : _D),
      delete_dist_table_after_used(_D == nullptr),
      heuristic(new Heuristic(ins, D, _objective)),
      scatter(nullptr),
      seed_refiner(0),
      refiner_pool(),
      OPEN(),
      EXPLORED(),
      H_init(nullptr),
      H_goal(nullptr),
      search_iter(0),
      time_initial_solution(-1),
      cost_initial_solution(-1),
      checkpoints(),
      objective(_objective),
      bound(_bound),
      min_next_bound(_min_next_bound),  // Initialize the pointer
      stop_flag(_stop_flag ? _stop_flag
                           : std::make_shared<std::atomic<bool>>(false)),
      f_root(INT_MAX)

{
}

Planner::~Planner()
{
  if (heuristic != nullptr) delete heuristic;
  if (scatter != nullptr) delete scatter;
  for (auto &pibt : pibts) delete pibt;
  if (delete_dist_table_after_used) delete D;
}

Solution Planner::solve()
{
  info(1, verbose, deadline, "start search");
  update_checkpoints();

  // insert initial node
  H_init = create_highlevel_node(ins->starts, nullptr);
  f_root = H_init->f;
  EXPLORED[ins->starts] = H_init;
  OPEN.push_front(H_init);

  set_scatter();
  set_pibt();

  // search loop
  while (!OPEN.empty() && !is_expired(deadline) &&
         !(stop_flag && stop_flag->load())) {
    search_iter += 1;
    update_checkpoints();

    // check pooled procedures (only if not told to stop)
    if (!stop_flag->load()) {
      refiner_pool.remove_if([&](auto &proc) {
        if (proc.wait_for(TIME_ZERO) != std::future_status::ready) return false;
        apply_new_solution(proc.get());
        // keep pool size only while actively searching
        if (!stop_flag->load()) {
          ++seed_refiner;
          refiner_pool.emplace_back(std::async(std::launch::async,
                                               &Planner::get_refined_plan, this,
                                               backtrack(H_goal)));
        }
        return true;
      });
    }

    // do not pop here!
    auto H = OPEN.front();

    // random insert after initial solution found
    if (H_goal != nullptr && get_random_float(MT) < RANDOM_INSERT_PROB2) {
      H = FLG_RANDOM_INSERT_INIT_NODE
              ? H_init
              : OPEN[get_random_int(MT, 0, OPEN.size() - 1)];
    }

    // check lower bounds
    if (H_goal != nullptr && H->f >= H_goal->f) {
      ++HNode::PRUNED_COUNT;
      ++HNode::PRUNED_HIST[H->f];
      OPEN.pop_front();
      continue;
    }

    // check goal condition
    if (H_goal == nullptr && is_same_config(H->C, ins->goals)) {
      time_initial_solution = elapsed_ms(deadline);
      cost_initial_solution = H->g;
      H_goal = H;
      info(1, verbose, deadline, "found initial solution, cost: ", H_goal->g);

      // —— optimality certification cases ——
      if (bound != INT_MAX) {  // ID/A* bounded: optimal
        *stop_flag = true;
        OPEN.clear();
        break;
      } else if (H->f == f_root) {  // DFS/A* with f == f_root: optimal
        *stop_flag = true;
        OPEN.clear();
        break;
      } else if (!FLG_STAR) {  // not doing star-search: stop here
        *stop_flag = true;     // treat as final; no waiting
        break;
      }

      // otherwise: suboptimal first solution → start refiners
      set_refiner();
      continue;
    } else if (is_same_config(H->C, ins->goals)) {
      if (H->f == f_root) {
        H_goal = H;
        *stop_flag = true;
        OPEN.clear();
        break;
      }
    }

    // low level search
    auto L = H->get_next_lowlevel_node(MT);

    if (L == nullptr) {
      ++HNode::EXP_COUNT;
      ++HNode::EXP_HIST[H->f];
      OPEN.pop_front();
      continue;
    }
    ++LNode::EXP_COUNT;
    ++LNode::EXP_HIST[H->f];

    // create successors at the high-level search
    auto Q_to = Config(N, nullptr);
    auto res = set_new_config(H, L, Q_to);
    delete L;
    if (!res) continue;

    // check explored list
    auto iter = EXPLORED.find(Q_to);
    if (iter != EXPLORED.end()) {
      // known configuration
      rewrite(H, iter->second);

      if (get_random_float(MT) >= RANDOM_INSERT_PROB1) {
        OPEN.push_front(iter->second);  // usual
      } else {
        OPEN.push_front(H_init);  // sometimes
      }
    } else {
      // new one -> insert
      auto H_new = create_highlevel_node(Q_to, H);
      if (H_new->f <= bound) {
        ++HNode::GEN_ACCEPTED_COUNT;
        ++HNode::GEN_ACCEPTED_HIST[H_new->f];
        EXPLORED[Q_to] = H_new;
        OPEN.push_front(H_new);
      } else {
        if (min_next_bound != nullptr) {
          *min_next_bound = std::min(*min_next_bound, H_new->f);
        }
      }
    }
  }

  // clear pooled operations
  bool is_optimal =
      (H_goal != nullptr && (OPEN.empty() || H_goal->f == f_root));
  if (!is_optimal && !stop_flag->load()) {
    for (auto &proc : refiner_pool) apply_new_solution(proc.get());
  } else {
    for (auto &proc : refiner_pool)
      if (proc.wait_for(TIME_ZERO) == std::future_status::ready)
        apply_new_solution(proc.get());
  }
  refiner_pool.clear();

  if (is_optimal) OPEN.clear();

  // end processing
  update_checkpoints();
  logging();
  auto solution = backtrack(H_goal);        // obtain solution
  for (auto p : EXPLORED) delete p.second;  // memory management
  return solution;
}

HNode *Planner::create_highlevel_node(const Config &Q, HNode *parent)
{
  auto g_val =
      (parent == nullptr) ? 0 : parent->g + get_edge_cost(parent->C, Q);
  auto h_val = heuristic->get(Q);
  auto H_new = new HNode(Q, D, parent, g_val, h_val);
  // Record this configuration in the EXPLORED map.
  // EXPLORED[Q] = H_new; DONE: This is now done outside
  return H_new;
}

void Planner::apply_new_solution(const Solution &plan)
{
  if (plan.empty() || (stop_flag && stop_flag->load())) return;
  info(3, verbose, deadline, "incorporate new solution");

  // forcibly insert configuration
  HNode *H_from = EXPLORED[plan[0]];
  HNode *H_to = nullptr;
  for (auto t = 1; t < plan.size(); ++t) {
    if (stop_flag && stop_flag->load()) return;

    auto &&Q = plan[t];
    auto iter = EXPLORED.find(Q);
    if (iter != EXPLORED.end()) {
      // known
      H_to = iter->second;
      rewrite(H_from, H_to);
    } else {
      // new
      auto g_val = H_from->g + get_edge_cost(H_from->C, Q);
      H_to = new HNode(Q, D, H_from, g_val, heuristic->get(Q));
      EXPLORED[Q] = H_to;
      OPEN.push_front(H_to);
    }

    // move the chain forward
    H_from = H_to;

    // If we already have a goal and it’s optimal => stop now
    if (H_goal != nullptr && H_goal->f == f_root) {
      if (stop_flag) stop_flag->store(true);
      OPEN.clear();
      return;
    }
  }

  // Also handle the case the last inserted node is the goal and optimal
  if (H_goal != nullptr && H_goal->f == f_root) {
    if (stop_flag) stop_flag->store(true);
    OPEN.clear();
  }
}

Solution Planner::backtrack(HNode *H)
{
  std::vector<Config> plan;
  auto _H = H;
  while (_H != nullptr) {
    plan.push_back(_H->C);
    _H = _H->parent;
  }
  std::reverse(plan.begin(), plan.end());
  return plan;
}

bool Planner::set_new_config(HNode *H, LNode *L, Config &Q_to)
{
  // worker-id, time -> configuration
  auto Q_cands = std::vector<Config>(PIBT_NUM, Config(N, nullptr));
  auto f_vals = std::vector<int>(PIBT_NUM, INT_MAX);

  // parallel
  auto worker = [&](int k) {
    // set constraints
    for (auto d = 0; d < L->depth; ++d) Q_cands[k][L->who[d]] = L->where[d];
    // PIBT
    auto res = pibts[k]->set_new_config(H->C, Q_cands[k], H->order);
    if (res)
      f_vals[k] = get_edge_cost(H->C, Q_cands[k]) + heuristic->get(Q_cands[k]);
  };
  if (FLG_MULTI_THREAD && PIBT_NUM > 1) {
    auto threads = std::vector<std::thread>();
    for (auto k = 0; k < PIBT_NUM; ++k) threads.emplace_back(worker, k);
    for (auto &th : threads) th.join();
  } else {
    for (auto k = 0; k < PIBT_NUM; ++k) worker(k);
  }

  // obtain the best score
  auto min_f_val = INT_MAX;
  auto min_f_val_idx = -1;
  for (auto k = 0; k < PIBT_NUM; ++k) {
    if (f_vals[k] < min_f_val) {
      min_f_val = f_vals[k];
      min_f_val_idx = k;
    }
  }

  if (min_f_val < INT_MAX) {
    auto &Q_win = Q_cands[min_f_val_idx];
    std::copy(Q_win.begin(), Q_win.end(), Q_to.begin());
    return true;
  } else {
    return false;
  }
}

void Planner::rewrite(HNode *H_from, HNode *H_to)
{
  if (stop_flag && stop_flag->load()) return;

  // update neighbors
  H_from->neighbor.insert(H_to);

  // Dijkstra
  std::queue<HNode *> Q({H_from});  // queue is sufficient
  while (!Q.empty()) {
    if (stop_flag && stop_flag->load()) return;

    auto n_from = Q.front();
    Q.pop();
    for (auto n_to : n_from->neighbor) {
      auto g_val = n_from->g + get_edge_cost(n_from->C, n_to->C);
      if (g_val < n_to->g) {
        if (n_to == H_goal) {
          info(2, verbose, deadline, "cost update: ", H_goal->g, " -> ", g_val);
        }
        // apply improvement
        n_to->g = g_val;
        n_to->f = n_to->g + n_to->h;
        n_to->parent = n_from;

        // if we just improved the goal to optimal => stop immediately
        if (n_to == H_goal && H_goal->f == f_root) {
          if (stop_flag) stop_flag->store(true);
          OPEN.clear();
          return;  // early out from rewrite
        }

        Q.push(n_to);
        if (H_goal != nullptr && n_to->f < H_goal->f) OPEN.push_front(n_to);
      }
    }
  }
}

int Planner::get_edge_cost(const Config &C1, const Config &C2)
{
  if (objective == OBJ_SUM_OF_COSTS) {
    auto cost = 0;
    for (uint i = 0; i < N; ++i) {
      // Increment cost if either configuration is not at the goal for this
      // agent.
      if (C1[i] != ins->goals[i] || C2[i] != ins->goals[i]) {
        cost += 1;
      }
    }
    return cost;
  } else {
    // default: makespan
    return 1;
  }
}

void Planner::set_scatter()
{
  if (!FLG_SCATTER) return;
  info(1, verbose, deadline, "start computing SUO");
  auto scatter_deadline =
      Deadline(deadline == nullptr
                   ? INT_MAX
                   : (deadline->time_limit_ms - elapsed_ms(deadline)) / 2);
  auto margin = SCATTER_MARGIN < 0 ? get_random_int(MT, 0, 30) : SCATTER_MARGIN;
  scatter = new Scatter(ins, D, &scatter_deadline, 3, verbose - 4, margin);
  scatter->construct();
  info(1, verbose, deadline, "finish computing SUO",
       ", collision count: ", scatter->CT.collision_cnt,
       ", scatter margin: ", scatter->cost_margin,
       ", sum_of_path_length: ", scatter->sum_of_path_length);
}

void Planner::set_pibt()
{
  for (auto k = 0; k < PIBT_NUM; ++k) {
    pibts.emplace_back(new PIBT(ins, D, k + seed, FLG_SWAP, scatter));
  }
}

void Planner::set_refiner()
{
  if (!FLG_REFINER) return;
  if (!FLG_MULTI_THREAD) return;
  if (stop_flag->load()) return;
  auto plan = backtrack(H_goal);
  info(2, verbose, deadline, "invoke refiners");
  for (auto k = 0; k < REFINER_NUM; ++k) {
    if (stop_flag->load()) break;
    ++seed_refiner;
    refiner_pool.emplace_back(
        std::async(std::launch::async, &Planner::get_refined_plan, this, plan));
  }
}

Solution Planner::get_refined_plan(const Solution &plan)
{
  if (stop_flag && stop_flag->load()) return Solution();
  auto MT_internal = std::mt19937(seed_refiner);
  if (depth < 1 && plan.size() > 3 &&
      get_random_float(MT_internal) < RECURSIVE_RATE) {
    // recursive LaCAM
    auto ins_tmp =
        Instance(ins->G, plan[get_random_int(MT_internal, 1, plan.size() - 2)],
                 ins->goals, N);
    auto deadline_tmp = Deadline(std::min(
        RECURSIVE_TIME_LIMIT,
        deadline == nullptr ? INT_MAX
                            : deadline->time_limit_ms - elapsed_ms(deadline)));
    auto planner_tmp = Planner(&ins_tmp, bound, 0, &deadline_tmp, objective,
                               seed_refiner, depth + 1, D, min_next_bound,
                               stop_flag);  // <— share the stop
    info(4, verbose, deadline, "refiner-", planner_tmp.seed,
         "\tactivated (recursive LaCAM)");
    auto res = planner_tmp.solve();
    info(4, verbose, deadline, "refiner-", planner_tmp.seed,
         "\tcompleted (recursive LaCAM)");
    return res;
  } else if (RECURSIVE_RATE < 1.0) {
    // iterative refinement
    return refine(ins, deadline, plan, D, seed_refiner, verbose - 4);
  } else {
    return Solution();
  }
}

void Planner::update_checkpoints()
{
  const auto time = elapsed_ms(deadline);
  while (time >= checkpoints.size() * CHECKPOINTS_DURATION) {
    checkpoints.push_back(H_goal != nullptr ? H_goal->f : CHECKPOINTS_NIL);
  }
}

std::string Planner::get_accumulative_histogram(const std::map<int, int> &hist,
                                                const std::string &name)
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
  for (auto &p : bounds) {
    if (!first) result += ",";
    first = false;
    result += std::to_string(p.first) + ":" + std::to_string(p.second);
  }

  result += "}";
  return result;
}

std::map<int, int> Planner::merge_histograms(const std::map<int, int> &hist1,
                                             const std::map<int, int> &hist2)
{
  std::map<int, int> merged = hist1;
  for (const auto &p : hist2) {
    merged[p.first] += p.second;
  }
  return merged;
}

void Planner::add_f_analysis(const std::map<int, int> &hist,
                             const std::string &name, int cstar)
{
  int less = 0, equal = 0, greater = 0;
  for (auto &p : hist) {
    if (p.first < cstar)
      less += p.second;
    else if (p.first == cstar)
      equal += p.second;
    else
      greater += p.second;
  }
  MSG +=
      "\n" + name + "_f<" + std::to_string(cstar) + "=" + std::to_string(less);
  MSG +=
      "\n" + name + "_f=" + std::to_string(cstar) + "=" + std::to_string(equal);
  MSG += "\n" + name + "_f>" + std::to_string(cstar) + "=" +
         std::to_string(greater);
}

void Planner::logging()
{
  if (depth > 0) return;
  MSG += "\ncheckpoints=";
  for (auto &k : checkpoints) MSG += std::to_string(k) + ",";
  MSG +=
      "\ncomp_time_initial_solution=" + std::to_string(time_initial_solution);
  MSG += "\ncost_initial_solution=" + std::to_string(cost_initial_solution);
  MSG += "\nsearch_iteration=" + std::to_string(search_iter);
  MSG += "\nnum_high_level_node=" + std::to_string(HNode::GEN_COUNT);
  MSG += "\nnum_low_level_node=" + std::to_string(LNode::GEN_COUNT);
  MSG += "\nnum_exp_high_level_node=" + std::to_string(HNode::EXP_COUNT);
  MSG += "\nnum_exp_low_level_node=" + std::to_string(LNode::EXP_COUNT);
  MSG += "\nnum_pruned_high_level_node=" + std::to_string(HNode::PRUNED_COUNT);
  MSG += "\nnum_generated_and_accepted_high_level_node=" +
         std::to_string(HNode::GEN_ACCEPTED_COUNT);
  MSG += "\nobjective=" + std::to_string(objective);
  MSG += "\nbound=" + std::to_string(bound);
  MSG += "\nnum_node_gen=" + std::to_string(EXPLORED.size());

  std::string solved_status;
  if (H_goal != nullptr && OPEN.empty()) {
    info(1, verbose, deadline, "solved optimally, cost:", H_goal->g);
    solved_status = "solved optimally";
  } else if (H_goal != nullptr) {
    info(1, verbose, deadline, "solved sub-optimally, cost:", H_goal->g);
    solved_status = "solved sub-optimally";
  } else if (OPEN.empty()) {
    info(1, verbose, deadline, "no solution");
    solved_status = "no solution";
  } else {
    info(1, verbose, deadline, "timeout");
    solved_status = "timeout";
  }
  info(1, verbose, deadline, "search iteration:", search_iter,
       "\texplored:", EXPLORED.size());

  MSG += "\nsolved_status=" + solved_status;

  // ——— dump the accumulative f‐value histograms ———
  // HNode histograms
  MSG += get_accumulative_histogram(HNode::GEN_HIST, "hnode_gen_hist");
  MSG += get_accumulative_histogram(HNode::EXP_HIST, "hnode_exp_hist");
  MSG += get_accumulative_histogram(HNode::PRUNED_HIST, "hnode_pruned_hist");
  MSG += get_accumulative_histogram(HNode::GEN_ACCEPTED_HIST,
                                    "hnode_gen_accepted_hist");

  // LNode histograms
  MSG += get_accumulative_histogram(LNode::GEN_HIST, "lnode_gen_hist");
  MSG += get_accumulative_histogram(LNode::EXP_HIST, "lnode_exp_hist");

  // Merged histogram: HNode EXP + PRUNED
  auto hnode_exp_pruned_merged =
      merge_histograms(HNode::EXP_HIST, HNode::PRUNED_HIST);
  MSG += get_accumulative_histogram(hnode_exp_pruned_merged,
                                    "hnode_exp_pruned_hist");

  // ——— if optimal, compute <, =, > counts for all histograms ———
  if (H_goal != nullptr && OPEN.empty()) {
    int cstar = H_goal->f;

    // Analysis for all histograms
    add_f_analysis(HNode::GEN_HIST, "hnode_gen", cstar);
    add_f_analysis(HNode::EXP_HIST, "hnode_exp", cstar);
    add_f_analysis(HNode::PRUNED_HIST, "hnode_pruned", cstar);
    add_f_analysis(HNode::GEN_ACCEPTED_HIST, "hnode_gen_accepted", cstar);
    add_f_analysis(LNode::GEN_HIST, "lnode_gen", cstar);
    add_f_analysis(LNode::EXP_HIST, "lnode_exp", cstar);
    add_f_analysis(hnode_exp_pruned_merged, "hnode_exp_pruned", cstar);
  }
}
