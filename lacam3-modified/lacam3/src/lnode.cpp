#include "../include/lnode.hpp"

int LNode::GEN_COUNT = 0;
int LNode::EXP_COUNT = 0;

std::map<int, int> LNode::GEN_HIST;
std::map<int, int> LNode::EXP_HIST;

LNode::LNode() : who(), where(), depth(0) { ++GEN_COUNT; }

LNode::LNode(LNode *parent, int i, Vertex *v)
    : who(parent->who), where(parent->where), depth(parent->depth + 1)
{
  ++GEN_COUNT;
  who.push_back(i);
  where.push_back(v);
}

LNode::~LNode(){};
