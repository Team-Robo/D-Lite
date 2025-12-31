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

#include <srl_dstar_lite/dstar.h>
#include <stdio.h>
#include <limits>

#ifdef USE_OPEN_GL
#ifdef MACOS
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif
#endif

/* void Dstar::Dstar()
 * --------------------------
 * Constructor sets constants.
 */
Dstar::Dstar(int map_width, int map_height): map_width(map_width), map_height(map_height)
{

  maxSteps = 80000; // node expansions before we give up
  C1 = 1;           // cost of an unseen cell

  int total_cells = map_width * map_height;
  cellArray.resize(total_cells);

  // Initialize defaults
  for(int i=0; i<total_cells; i++) {
      cellArray[i].g = INFINITY;
      cellArray[i].rhs = INFINITY;
      cellArray[i].cost = C1; // Default traversal cost
      cellArray[i].in_open_list = false;
  }
}

/* float Dstar::keyHashCode(state u)
 * --------------------------
 * Returns the key hash code for the state u, this is used to compare
 * a state that have been updated
 */
// float Dstar::keyHashCode(state u) { return (float)(u.k.first + 1193 * u.k.second); }

/* bool Dstar::isValid(state u)
 * --------------------------
 * Returns true if state u is on the open list or not by checking if
 * it is in the hash table.
 */
bool Dstar::isValid(state u)
{
  int idx =toIndex(u);
  if (idx < 0 || idx >= (int)cellArray.size()) return false;
  
  if (!cellArray[idx].in_open_list) return false;
  
  // Lazy Removal check:
  // If the node in the PQ has a different key than the current 'real' key, it's old.
  return close(u.k.first, cellArray[idx].open_key.first) && 
         close(u.k.second, cellArray[idx].open_key.second);
}

double Dstar::getCellCost(int x, int y) {
  int idx = toIndex(x, y);
  if (idx < 0 || idx >= (int)cellArray.size()) return INFINITY;
  return cellArray[idx].cost;
}

/* void Dstar::getPath()
 * --------------------------
 * Returns the path created by replan()
 */
list< state > Dstar::getPath() { return path; }

/* bool Dstar::occupied(state u)
 * --------------------------
 * returns true if the cell is occupied (non-traversable), false
 * otherwise. non-traversable are marked with a cost < 0.
 */
bool Dstar::occupied(state u)
{
  int idx = toIndex(u);
  if (idx < 0 || idx >= (int)cellArray.size()) return true; // Out of bounds is occupied
  return (cellArray[idx].cost < 0);
}

/* void Dstar::init(int sX, int sY, int gX, int gY)
 * --------------------------
 * Init dstar with start and goal coordinates, rest is as per
 * [S. Koenig, 2002]
 */
void Dstar::init(int sX, int sY, int gX, int gY)
{
  path.clear();
  while (!openList.empty())
    openList.pop();

  k_m = 0;

  s_start.x = sX;
  s_start.y = sY;
  s_goal.x = gX;
  s_goal.y = gY;

  // Reset Grid
  int total = map_width * map_height;
  for(int i=0; i<total; i++) {
      cellArray[i].g = INFINITY;
      cellArray[i].rhs = INFINITY;
      cellArray[i].in_open_list = false;
      // Note: We usually KEEP the costs, don't reset .cost here!
  }

  // Set Goal
  int goal_idx = toIndex(s_goal);
  cellArray[goal_idx].rhs = 0;
  insert(s_goal);

  // Set Start
  s_last = s_start;
}

/* void Dstar::makeNewCell(state u)
 * --------------------------
 * Checks if a cell is in the hash table, if not it adds it in.
 */
//void Dstar::makeNewCell(state u)
//{

  //if (cellHash.find(u) != cellHash.end())
    //return;

  //cellInfo tmp;
  //tmp.g = tmp.rhs = INFINITY;
  //tmp.cost = C1;
  //cellHash[u] = tmp;
//}

/* double Dstar::getG(state u)
 * --------------------------
 * Returns the G value for state u.
 */
double Dstar::getG(state u)
{
  int idx = toIndex(u);
  if (idx < 0 || idx >= (int)cellArray.size()) return INFINITY;
  return cellArray[idx].g;
}

/* double Dstar::getRHS(state u)
 * --------------------------
 * Returns the rhs value for state u.
 */
double Dstar::getRHS(state u)
{
  if (u == s_goal) return 0;
  int idx = toIndex(u);
  if (idx < 0 || idx >= (int)cellArray.size()) return INFINITY;
  return cellArray[idx].rhs;  
}

/* void Dstar::setG(state u, double g)
 * --------------------------
 * Sets the G value for state u
 */
void Dstar::setG(state u, double g)
{
  int idx = toIndex(u);
  cellArray[idx].g = g;
}

/* void Dstar::setRHS(state u, double rhs)
 * --------------------------
 * Sets the rhs value for state u
 */
double Dstar::setRHS(state u, double rhs)
{
  int idx = toIndex(u);
  cellArray[idx].rhs = rhs;
}

/* double Dstar::eightCondist(state a, state b)
 * --------------------------
 * Returns the 8-way distance between state a and state b.
 */
double Dstar::eightCondist(state a, state b)
{
  double temp;
  double min = abs(a.x - b.x);
  double max = abs(a.y - b.y);
  if (min > max)
  {
    double temp = min;
    min = max;
    max = temp;
  }
  return ((M_SQRT2 - 1.0) * min + max);
}

/* int Dstar::computeShortestPath()
 * --------------------------
 * As per [S. Koenig, 2002] except for 2 main modifications:
 * 1. We stop planning after a number of steps, 'maxsteps' we do this
 *    because this algorithm can plan forever if the start is
 *    surrounded by obstacles.
 * 2. We lazily remove states from the open list so we never have to
 *    iterate through it.
 */
int Dstar::computeShortestPath()
{

  list< state > s;
  list< state >::iterator i;

  if (openList.empty())
    return 1;

  int k = 0;
  while ((!openList.empty()) && (openList.top() < (s_start = calculateKey(s_start))) ||
         (getRHS(s_start) != getG(s_start)))
  {

    if (k++ > maxSteps)
    {
      fprintf(stderr, "At maxsteps\n");
      return -1;
    }

    state u;

    bool test = (getRHS(s_start) != getG(s_start));

    // lazy remove
    while (1)
    {
      if (openList.empty())
        return 1;

      u = openList.top();
      openList.pop();

      if (!isValid(u))
        continue;
      if (!(u < s_start) && (!test))
        return 2;
      break;
    }
    
    // Remove from "Open Set" tracking
    int idx = toIndex(u);
    cellArray[idx].in_open_list = false;

    state k_old = u;

    if (k_old < calculateKey(u))
    { // u is out of date
      insert(u);
    }
    else if (getG(u) > getRHS(u))
    { // needs update (got better)
      setG(u, getRHS(u));
      getPred(u, s);
      for (i = s.begin(); i != s.end(); i++)
      {
        updateVertex(*i);
      }
    }
    else
    { // g <= rhs, state has got worse
      setG(u, INFINITY);
      getPred(u, s);
      for (i = s.begin(); i != s.end(); i++)
      {
        updateVertex(*i);
      }
      updateVertex(u);
    }
  }
  return 0;
}

/* bool Dstar::close(double x, double y)
 * --------------------------
 * Returns true if x and y are within 10E-5, false otherwise
 */
bool Dstar::close(double x, double y)
{

  if (std::isinf(x) && std::isinf(y))
    return true;
  return (fabs(x - y) < 0.00001);
}

/* void Dstar::updateVertex(state u)
 * --------------------------
 * As per [S. Koenig, 2002]
 */
void Dstar::updateVertex(state u)
{

  list< state > s;
  list< state >::iterator i;

  if (u != s_goal)
  {
    getSucc(u, s);
    double tmp = INFINITY;
    double tmp2;

    for (i = s.begin(); i != s.end(); i++)
    {
      tmp2 = getG(*i) + cost(u, *i);
      if (tmp2 < tmp)
        tmp = tmp2;
    }
    if (!close(getRHS(u), tmp))
      setRHS(u, tmp);
  }

  if (!close(getG(u), getRHS(u)))
    insert(u);
}

/* void Dstar::insert(state u)
 * --------------------------
 * Inserts state u into openList and openHash.
 */
void Dstar::insert(state u)
{
  
  u = calculateKey(u);
  int idx = toIndex(u);
  
  cellArray[idx].open_key = u.k;
  cellArray[idx].in_open_list = true;

  openList.push(u);
}

/* void Dstar::remove(state u)
 * --------------------------
 * Removes state u from openHash. The state is removed from the
 * openList lazilily (in replan) to save computation.
 */
// void Dstar::remove(state u)
// {
// 
//   ds_oh::iterator cur = openHash.find(u);
//   if (cur == openHash.end())
//     return;
//   openHash.erase(cur);
// }

/* double Dstar::trueDist(state a, state b)
 * --------------------------
 * Euclidean cost between state a and state b.
 */
double Dstar::trueDist(state a, state b)
{

  float x = a.x - b.x;
  float y = a.y - b.y;
  return sqrt(x * x + y * y);
}

/* double Dstar::heuristic(state a, state b)
 * --------------------------
 * Pretty self explanitory, the heristic we use is the 8-way distance
 * scaled by a constant C1 (should be set to <= min cost).
 */
double Dstar::heuristic(state a, state b) { return eightCondist(a, b) * C1; }

/* state Dstar::calculateKey(state u)
 * --------------------------
 * As per [S. Koenig, 2002]
 */
state Dstar::calculateKey(state u)
{

  double val = fmin(getRHS(u), getG(u));

  u.k.first = val + heuristic(u, s_start) + k_m;
  u.k.second = val;

  return u;
}

/* double Dstar::cost(state a, state b)
 * --------------------------
 * Returns the cost of moving from state a to state b. This could be
 * either the cost of moving off state a or onto state b, we went with
 * the former. This is also the 8-way cost.
 */
double Dstar::cost(state a, state b)
{

  int xd = abs(a.x - b.x);
  int yd = abs(a.y - b.y);
  double scale = 1;

  if (xd + yd > 1)
    scale = M_SQRT2;
  
  int idx = toIndex(a);
  double cell_cost = cellArray[idx].cost;

  if (cell_cost < 0) return INFINITY; // Lethal check
  return scale * cell_cost;
}

/* void Dstar::updateCell(int x, int y, double val)
 * --------------------------
 * As per [S. Koenig, 2002]
 */
void Dstar::updateCell(int x, int y, double val)
{
  int idx = toIndex(x, y);
  if (idx < 0 || idx >= (int)cellArray.size()) return;

  state u; u.x = x; u.y = y;
  //if ((u == s_start) || (u == s_goal))
  if (u == s_start) 
    return;

  cellArray[idx].cost = val;
  
  updateVertex(u);
  
  // Update neighbors
  list<state> neighbors;
  getPred(u, neighbors);
  for (state n : neighbors) updateVertex(n);
}

/* void Dstar::getSucc(state u,list<state> &s)
 * --------------------------
 * Returns a list of successor states for state u, since this is an
 * 8-way graph this list contains all of a cells neighbours. Unless
 * the cell is occupied in which case it has no successors.
 */
void Dstar::getSucc(state u, list< state >& s)
{
  s.clear();
  u.k = {-1,-1};

  // Occupancy check for the CENTER node
  if (occupied(u)) return;

  for(int i=0; i<8; i++) {
    u.x += dx[i];
    u.y += dy[i];

    // Bounds Check
    if(u.x >= 0 && u.x < map_width && u.y >= 0 && u.y < map_height) {
      // if (!occupied(u)) 
        s.push_front(u);
    }
  }
}

/* void Dstar::getPred(state u,list<state> &s)
 * --------------------------
 * Returns a list of all the predecessor states for state u. Since
 * this is for an 8-way connected graph the list contails all the
 * neighbours for state u. Occupied neighbours are not added to the
 * list.
 */
void Dstar::getPred(state u, list< state >& s)
{
  s.clear();
  u.k = {-1, -1};

  // state ua, ub;
  for(int i=0; i<8; i++) {
      u.x += dx[i];
      u.y += dy[i];

      // BOUNDS CHECK + OCCUPANCY CHECK
      if(u.x >= 0 && u.x < map_width && u.y >= 0 && u.y < map_height) {
          if (!occupied(u)) {
              s.push_front(u);
          }
      }
  }

  /*
  u.x += 1;
  if (!occupied(u))
    s.push_front(u);
  u.y += 1; // Case 1

  ua.x = u.x - 1;
  ua.y = u.y;
  ub.x = u.x;
  ub.y = u.y - 1;
  if (!occupied(u) && !occupied(ua) && !occupied(ub))
    s.push_front(u);

  u.x -= 1;
  if (!occupied(u))
    s.push_front(u);

  u.x -= 1; // Case 2
  ua.x = u.x + 1;
  ua.y = u.y;
  ub.x = u.x;
  ub.y = u.y - 1;
  if (!occupied(u) && !occupied(ua) && !occupied(ub))
    s.push_front(u);

  u.y -= 1;
  if (!occupied(u))
    s.push_front(u);

  u.y -= 1; // Case 3
  ua.x = u.x;
  ua.y = u.y + 1;
  ub.x = u.x + 1;
  ub.y = u.y;
  if (!occupied(u) && !occupied(ua) && !occupied(ub))
    s.push_front(u);

  u.x += 1;
  if (!occupied(u))
    s.push_front(u);

  u.x += 1; // Case 4
  ua.x = u.x;
  ua.y = u.y + 1;
  ub.x = u.x - 1;
  ub.y = u.y;
  if (!occupied(u) && !occupied(ua) && !occupied(ub))
    s.push_front(u);
  */
}

/* void Dstar::updateStart(int x, int y)
 * --------------------------
 * Update the position of the robot, this does not force a replan.
 */
void Dstar::updateStart(int x, int y)
{

  s_start.x = x;
  s_start.y = y;

  k_m += heuristic(s_last, s_start);

  s_start = calculateKey(s_start);
  s_last = s_start;
}

/* void Dstar::updateGoal(int x, int y)
 * --------------------------
 * This is somewhat of a hack, to change the position of the goal we
 * first save all of the non-empty on the map, clear the map, move the
 * goal, and re-add all of non-empty cells. Since most of these cells
 * are not between the start and goal this does not seem to hurt
 * performance too much. Also it free's up a good deal of memory we
 * likely no longer use.
 */
void Dstar::updateGoal(int x, int y)
{

  // Moving goal in D* Lite is expensive because waves propagate FROM goal.
  // We must re-init if goal jumps. 
  // Original code saved obstacles and re-inited.
  
  // Simplest valid approach for array:
  init(s_start.x, s_start.y, x, y);
  
  // Note: If you want to keep obstacle memory, you don't need to do anything extra
  // because 'cellArray' persists costs! init() only resets g and rhs.
  // So this is actually faster than the original implementation!

  /*
  list< pair< ipoint2, double > > toAdd;
  pair< ipoint2, double > tp;

  ds_ch::iterator i;
  list< pair< ipoint2, double > >::iterator kk;

  for (i = cellHash.begin(); i != cellHash.end(); i++)
  {
    if (!close(i->second.cost, C1))
    {
      tp.first.x = i->first.x;
      tp.first.y = i->first.y;
      tp.second = i->second.cost;
      toAdd.push_back(tp);
    }
  }

  cellHash.clear();
  openHash.clear();

  while (!openList.empty())
    openList.pop();

  k_m = 0;

  s_goal.x = x;
  s_goal.y = y;

  cellInfo tmp;
  tmp.g = INFINITY;
  tmp.rhs = 0;
  tmp.cost = C1;

  cellHash[s_goal] = tmp;

  tmp.g = tmp.rhs = INFINITY;
  tmp.cost = C1;
  cellHash[s_start] = tmp;

  insert(s_goal);
  s_last = s_start;

  for (kk = toAdd.begin(); kk != toAdd.end(); kk++)
  {
    updateCell(kk->first.x, kk->first.y, kk->second);
  }
  */
}

/* bool Dstar::replan()
 * --------------------------
 * Updates the costs for all cells and computes the shortest path to
 * goal. Returns true if a path is found, false otherwise. The path is
 * computed by doing a greedy search over the cost+g values in each
 * cells. In order to get around the problem of the robot taking a
 * path that is near a 45 degree angle to goal we break ties based on
 *  the metric euclidean(state, goal) + euclidean(state,start).
 */
bool Dstar::replan()
{

  path.clear();

  int res = computeShortestPath();
  // printf("res: %d ols: %d ohs: %d tk: [%f %f] sk: [%f %f] sgr:
  // (%f,%f)\n",res,openList.size(),openHash.size(),openList.top().k.first,openList.top().k.second, s_start.k.first,
  // s_start.k.second,getRHS(s_start),getG(s_start));

  if (res < 0)
  {
    fprintf(stderr, "NO PATH TO GOAL\n");
    return false;
  }
  list< state > n;
  list< state >::iterator i;

  state cur = s_start;

  if (std::isinf(getG(s_start)))
  {
    fprintf(stderr, "NO PATH TO GOAL\n");
    return false;
  }

  int steps = 0;
  while (cur != s_goal)
  {

    path.push_back(cur);
    getSucc(cur, n);

    if (n.empty())
    {
      fprintf(stderr, "NO PATH TO GOAL\n");
      return false;
    }

    double cmin = INFINITY;
    double tmin;
    state smin;

    for (i = n.begin(); i != n.end(); i++)
    {

      // if (occupied(*i)) continue;
      double val = cost(cur, *i);
      double val2 = trueDist(*i, s_goal) + trueDist(s_start, *i); // (Euclidean) cost to goal + cost to pred
      val += getG(*i);

      if (close(val, cmin))
      {
        if (tmin > val2)
        {
          tmin = val2;
          cmin = val;
          smin = *i;
        }
      }
      else if (val < cmin)
      {
        tmin = val2;
        cmin = val;
        smin = *i;
      }
    }

    // If no valid neighbor was found, we are stuck.
    // Do NOT proceed with garbage coordinates.
    if (std::isinf(cmin)) {
        fprintf(stderr, "NO PATH TO GOAL (All neighbors blocked or infinite cost)\n");
        return false;
    }

    // --- DEBUG: Print CHOSEN NEXT position ---
    // This lets you see where the robot decided to go next.
    // If you see A -> B, then B -> A, you have proof of the loop.
    if (steps >= 20000 && steps < 20010) { // Only print if the path is getting suspiciously long
        fprintf(stderr, "   -> Choosing neighbor (%d, %d) with cost %.2f\n", smin.x, smin.y, cmin);
    }
    n.clear();
    cur = smin;
    steps++;
  }
  path.push_back(s_goal);
  return true;
}

#ifdef USE_OPEN_GL

void Dstar::draw()
{

  ds_ch::iterator iter;
  ds_oh::iterator iter1;
  state t;

  list< state >::iterator iter2;

  glBegin(GL_QUADS);
  for (iter = cellHash.begin(); iter != cellHash.end(); iter++)
  {
    if (iter->second.cost == 1)
      glColor3f(0, 1, 0);
    else if (iter->second.cost < 0)
      glColor3f(1, 0, 0);
    else
      glColor3f(0, 0, 1);
    drawCell(iter->first, 0.45);
  }

  glColor3f(1, 1, 0);
  drawCell(s_start, 0.45);
  glColor3f(1, 0, 1);
  drawCell(s_goal, 0.45);

  for (iter1 = openHash.begin(); iter1 != openHash.end(); iter1++)
  {
    glColor3f(0.4, 0, 0.8);
    drawCell(iter1->first, 0.2);
  }

  glEnd();

  glLineWidth(4);
  glBegin(GL_LINE_STRIP);
  glColor3f(0.6, 0.1, 0.4);

  for (iter2 = path.begin(); iter2 != path.end(); iter2++)
  {
    glVertex3f(iter2->x, iter2->y, 0.2);
  }
  glEnd();
}

void Dstar::drawCell(state s, float size)
{

  float x = s.x;
  float y = s.y;

  glVertex2f(x - size, y - size);
  glVertex2f(x + size, y - size);
  glVertex2f(x + size, y + size);
  glVertex2f(x - size, y + size);
}

#else
void Dstar::draw() {}
void Dstar::drawCell(state s, float z) {}
#endif
