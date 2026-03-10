/*
 * lacam-star
 */

#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <vector>

#include "dist_table.hpp"
#include "graph.hpp"
#include "instance.hpp"
#include "utils.hpp"


// objective function
enum Objective { OBJ_NONE, OBJ_MAKESPAN, OBJ_SUM_OF_LOSS };
std::ostream& operator<<(std::ostream& os, const Objective objective);

// PIBT agent
struct Agent {
  const uint id;
  Vertex* v_now;   // current location
  Vertex* v_next;  // next location
  Agent(uint _id) : id(_id), v_now(nullptr), v_next(nullptr) {}
};
using Agents = std::vector<Agent*>;

// low-level node
struct LNode {
  static int GEN_COUNT;
  static int EXP_COUNT;
  static std::map<int, int> GEN_HIST;  // parent f → # generated
  static std::map<int, int> EXP_HIST;  // parent f → # expanded

  std::vector<uint> who;
  Vertices where;
  const uint depth;
  LNode(LNode* parent = nullptr, uint i = 0,
        Vertex* v = nullptr);  // who and where
};

// high-level node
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

  // tree
  HNode* parent;
  std::set<HNode*> neighbor;

  // costs
  uint g;        // g-value (might be updated)
  const uint h;  // h-value
  int f;         // g + h (might be updated)

  // for low-level search
  std::vector<float> priorities;
  std::vector<uint> order;
  std::queue<LNode*> search_tree;

  HNode(const Config& _C, DistTable& D, HNode* _parent, const uint _g,
        const uint _h);
  ~HNode();
};
using HNodes = std::vector<HNode*>;

struct Planner {
  const Instance* ins;
  const Deadline* deadline;
  std::mt19937* MT;
  const int verbose;

  // hyper parameters
  const Objective objective;
  const float RESTART_RATE;  // random restart

  HNode* H_goal;  // goal node
  std::stack<HNode*> OPEN;

  // solver utils
  const uint N;       // number of agents
  const uint V_size;  // number o vertices
  DistTable D;
  uint search_iteration;  // auxiliary
  int time_initial_solution;
  int cost_initial_solution;
  // used in PIBT
  std::vector<std::array<Vertex*, 5>> C_next;  // next locations, used in PIBT
  std::vector<float> tie_breakers;             // random values, used in PIBT
  Agents A;
  Agents occupied_now;   // for quick collision checking
  Agents occupied_next;  // for quick collision checking

  static std::string SEARCH_STRATEGY;
  int bound;
  int* min_next_bound;

  std::shared_ptr<std::atomic<bool>>
      stop_flag;         // shared stop across recursions/callers
  int f_root = INT_MAX;  // root f-value for optimality test

  Planner(const Instance* _ins, int bound, const Deadline* _deadline,
          std::mt19937* _MT, const int _verbose = 0,
          // other parameters
          const Objective _objective = OBJ_NONE,
          const float _restart_rate = 0.001, int* min_next_bound = nullptr,
          std::shared_ptr<std::atomic<bool>> _stop_flag = nullptr);
  ~Planner();
  Solution solve(std::string& additional_info);
  void expand_lowlevel_tree(HNode* H, LNode* L);
  void rewrite(HNode* H_from, HNode* T, HNode* H_goal,
               std::stack<HNode*>& OPEN);
  uint get_edge_cost(const Config& C1, const Config& C2);
  uint get_edge_cost(HNode* H_from, HNode* H_to);
  uint get_h_value(const Config& C);
  bool get_new_config(HNode* H, LNode* L);
  bool funcPIBT(Agent* ai);

  // swap operation
  Agent* swap_possible_and_required(Agent* ai);
  bool is_swap_required(const uint pusher, const uint puller,
                        Vertex* v_pusher_origin, Vertex* v_puller_origin);
  bool is_swap_possible(Vertex* v_pusher_origin, Vertex* v_puller_origin);

  // utilities
  template <typename... Body>
  void solver_info(const int level, Body&&... body)
  {
    if (verbose < level) return;
    std::cout << "elapsed:" << std::setw(6) << elapsed_ms(deadline) << "ms"
              << "  search_iteration:" << std::setw(8) << search_iteration
              << "  node_cnt:" << std::setw(8) << HNode::GEN_COUNT << "\t";
    info(level, verbose, (body)...);
  }
  std::string get_accumulative_histogram(const std::map<int, int>& hist,
                                         const std::string& name);
  std::map<int, int> merge_histograms(const std::map<int, int>& hist1,
                                      const std::map<int, int>& hist2);
  void add_f_analysis(const std::map<int, int>& hist, const std::string& name,
                      int cstar, std::string& additional_info);
};
