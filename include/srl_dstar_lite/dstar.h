/*
    D* Lite
    Copyright (C) 2007, James Neufeld (neufeld@cs.ualberta.ca)

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>

 */

#ifndef DSTAR_H
#define DSTAR_H

#include <vector>
#include <list>
#include <math.h>
#include <queue>
#include <stack>

using namespace std;
// using namespace __gnu_cxx;

class state
{
public:
  int x;
  int y;
  int theta;
  pair< double, double > k;

  bool operator==(const state& s2) const { return ((x == s2.x) && (y == s2.y)); }

  bool operator!=(const state& s2) const { return ((x != s2.x) || (y != s2.y)); }

  bool operator>(const state& s2) const
  {
    if (k.first - 0.00001 > s2.k.first)
      return true;
    else if (k.first < s2.k.first - 0.00001)
      return false;
    return k.second > s2.k.second;
  }

  bool operator<=(const state& s2) const
  {
    if (k.first < s2.k.first)
      return true;
    else if (k.first > s2.k.first)
      return false;
    return k.second < s2.k.second + 0.00001;
  }

  bool operator<(const state& s2) const
  {
    if (k.first + 0.000001 < s2.k.first)
      return true;
    else if (k.first - 0.000001 > s2.k.first)
      return false;
    return k.second < s2.k.second;
  }
};

//struct ipoint2
//{
//  int x, y;
//};

struct cellInfo
{

  double g;
  double rhs;
  double cost;

  pair<double, double> open_key;
  bool in_open_list;
};

//class state_hash
//{
//public:
//  size_t operator()(const state& s) const { return s.x + 34245 * s.y; }
//};

typedef priority_queue< state, vector< state >, greater< state > > ds_pq;
//typedef unordered_map< state, cellInfo, state_hash > ds_ch;
//typedef unordered_map< state, pair<double, double>, state_hash > ds_oh;

class Dstar
{

public:
  Dstar(int map_width, int map_height);
  void init(int sX, int sY, int gX, int gY);
  void updateCell(int x, int y, double val);
  void updateStart(int x, int y);
  void updateGoal(int x, int y);
  bool replan();
  void draw();
  void drawCell(state s, float z);

  list< state > getPath();

  double getCellCost(int x, int y);

private:
  std::vector<cellInfo> cellArray;
  // Index helper
  inline int toIndex(int x, int y) { return y * map_width + x; }
  inline int toIndex(state s) { return s.y * map_width + s.x; }

  list< state > path;

  double C1;
  double k_m;
  state s_start, s_goal, s_last;
  int maxSteps;

  ds_pq openList;
  //ds_ch cellHash;
  //ds_oh openHash;

  bool close(double x, double y);
  //void makeNewCell(state u);
  double getG(state u);
  double getRHS(state u);
  void setG(state u, double g);
  double setRHS(state u, double rhs);
  double eightCondist(state a, state b);
  int computeShortestPath();
  void updateVertex(state u);
  void insert(state u);
  // void remove(state u);
  double trueDist(state a, state b);
  double heuristic(state a, state b);
  state calculateKey(state u);
  void getSucc(state u, list< state >& s);
  void getPred(state u, list< state >& s);
  double cost(state a, state b);
  bool occupied(state u);
  bool isValid(state u);
  // float keyHashCode(state u);
  int map_width;
  int map_height;
  int dx[8] = {1, 0, -1, -1, 0, 0, 1, 1};
  int dy[8] = {0, 1, 0, 0, -1, -1, 0, 0};
};

#endif
