/*=================================================================
 *
 * planner.cpp
 *
 *=================================================================*/
#include "../include/planner.h"
#include <math.h>
#include <iostream>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>
#include <chrono>

// Hash function for std::tuple<int, int, int>
namespace std
{
    template <>
    struct hash<std::tuple<int, int, int>>
    {
        std::size_t operator()(const std::tuple<int, int, int> &key) const
        {
            std::size_t h1 = std::hash<int>()(std::get<0>(key));
            std::size_t h2 = std::hash<int>()(std::get<1>(key));
            std::size_t h3 = std::hash<int>()(std::get<2>(key));
            return h1 ^ (h2 << 1) ^ (h3 << 2);
        }
    };
}

#define GETMAPINDEX(X, Y, XSIZE, YSIZE) ((Y - 1) * XSIZE + (X - 1))

#if !defined(MAX)
#define MAX(A, B) ((A) > (B) ? (A) : (B))
#endif

#if !defined(MIN)
#define MIN(A, B) ((A) < (B) ? (A) : (B))
#endif

#define NUMOFDIRS 8

// ------------------------------------------------------------- Global Variables --------------------------------------------------------
bool isFirstRun = true;
int *hGrid = nullptr; // Heuristics grid to be populated using dijkstra (Sgoal to all nodes)
std::tuple<int, int, int> goalXYtGlobal; // To store the selected goal pose from target trajectory
// ---------------------------------------------------------------------------------------------------------------------------------------

struct State
{
    int x, y, time; // state of the node
    float g;        // g values
    float h;        // heuristic values
    float f;        // f values
    State *parent;  // pointer to parent node
    // bool operator>(const State& otherState) const { return f < otherState.f; }
};

struct CompareF
{
    bool operator()(const State *a, const State *b) const
    {
        return a->f > b->f; // lowest f at the top
    }
};

float getHeuristic(int x, int y, float epsilon=1.0)
{
    return epsilon * hGrid[GETMAPINDEX(x, y, 0, 0)];
}

float getGValue(float predG, int predX, int predY, int dX, int dY)
{
    float cost = (dX == 0 && dY == 0) ? 0.5 : 1; // 0.5 for staying in place, 1 for moving
    return predG + cost;
}

float getGValue(int *map, int x_size, int y_size, float predG, int predX, int predY, int dX, int dY)
{
    int newx = predX + dX;
    int newy = predY + dY;
    float newCost = map[GETMAPINDEX(newx, newy, x_size, y_size)];
    return predG + newCost;
}

void runDijkstra(int *hGrid, int *map, int collision_thresh, int x_size, int y_size, int startX, int startY)
{
    int dX[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    int dY[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

    // Initialize starting cell with 0 cost
    hGrid[GETMAPINDEX(startX, startY, x_size, y_size)] = 0;

    // Priority queue to store open states (cost,x,y)
    std::priority_queue<
        std::tuple<int, int, int>,
        std::vector<std::tuple<int, int, int>>,
        std::greater<std::tuple<int, int, int>>>
        pq;
    pq.push(std::make_tuple(0, startX, startY));

    while (!pq.empty())
    {
        std::tuple<int, int, int> costXY = pq.top();
        int cost = std::get<0>(costXY);
        int x = std::get<1>(costXY);
        int y = std::get<2>(costXY);
        pq.pop();

        // If the cost is greater than the recorded cost, skip
        if (cost > hGrid[GETMAPINDEX(x, y, x_size, y_size)])
        {
            continue;
        }

        // Explore neighbors
        for (int dir = 0; dir < 8; dir++)
        {
            int newx = x + dX[dir];
            int newy = y + dY[dir];

            // Skip if new state is out of bounds
            if (newx < 1 || newx > x_size || newy < 1 || newy > y_size)
            {
                continue;
            }

            // Skip if the new state is an obstacle
            if ((map[GETMAPINDEX(newx, newy, x_size, y_size)] < 0) || (map[GETMAPINDEX(newx, newy, x_size, y_size)] >= collision_thresh))
            { // if invalid
                continue;
            }

            int newCost = cost + 1; // Assuming uniform cost for Dijkstra

            // If new cost is better, update and push to priority queue
            if (newCost < hGrid[GETMAPINDEX(newx, newy, x_size, y_size)])
            {
                hGrid[GETMAPINDEX(newx, newy, x_size, y_size)] = newCost;
                pq.push(std::make_tuple(newCost, newx, newy));
            }
        }
    }
}

std::tuple<int, int, int> getClosestViableTarget(
    int *map,
    int collision_thresh,
    int x_size,
    int y_size,
    int target_steps,
    int *target_traj,
    int minViableIdx,
    int bufferTime = 1)
{
    std::tuple<int, int, int> bestTarget = std::make_tuple(-1, -1, -1);
    int bestCost = std::numeric_limits<int>::max();
    // Iterate through the target trajectory starting from minViableIdx
    // Find the viable cell with lowest dijkstra cost
    for (int i = minViableIdx + bufferTime; i < target_steps; i++)
    {
        int targetX = target_traj[i];
        int targetY = target_traj[i + target_steps];
        int cost = hGrid[GETMAPINDEX(targetX, targetY, x_size, y_size)];

        int timeAvailable = i - (minViableIdx + bufferTime); // Max time available for robot reach the target

        // Skip if not viable (robot cannot reach in time)
        if (cost > timeAvailable)
        {
            continue;
        }

        if (cost < bestCost)
        {
            bestCost = cost;
            bestTarget = std::make_tuple(targetX, targetY, i);
        }
    }

    // Print if not target found
    if (std::get<0>(bestTarget) == -1)
    {
        std::cout << "No viable target found in trajectory!" << std::endl;
    }

    return bestTarget;
}

void initPlanner(int *map, int collision_thresh, int x_size, int y_size, int robotposeX, int robotposeY, int target_steps, int *target_traj)
{
    // Record starting time
    auto tick = std::chrono::high_resolution_clock::now();
    // Initialize a new grid with the same size as the map where each cell is infinity
    hGrid = new int[x_size * y_size];
    for (int i = 0; i < x_size * y_size; ++i)
    {
        hGrid[i] = std::numeric_limits<int>::max();
    }

    // Calculate time to reach from Sgoal to all nodes using Dijkstra
    runDijkstra(hGrid, map, collision_thresh, x_size, y_size, robotposeX, robotposeY);

    // Print hGrid in tabular format
    // std::cout << "Heuristic Grid (hGrid):" << std::endl;
    // std::cout << std::endl;
    // for (int y = 1; y <= y_size; ++y)
    // {
    //     for (int x = 1; x <= x_size; ++x)
    //     {
    //         int cost = hGrid[GETMAPINDEX(x, y, x_size, y_size)];
    //         if (cost == std::numeric_limits<int>::max())
    //         {
    //             std::cout << "Inf\t";
    //         }
    //         else
    //         {
    //             std::cout << cost << "\t";
    //         }
    //     }
    //     std::cout << std::endl;
    // }

    auto timeDijkstraDone = std::chrono::high_resolution_clock::now();
    double durationDijkstra = std::chrono::duration_cast<std::chrono::duration<double>>(timeDijkstraDone - tick).count();
    std::cout << "Dijkstra running time: " << durationDijkstra << " s" << std::endl;

    // If dijktra took too long, set a minimum viable index to skip some initial target poses
    int minViableIdx = 1 + durationDijkstra * 2.0; // Multiplied by two to account for the second dijkstra run later

    std::cout << "Minimum viable target index: " << minViableIdx << std::endl;

    // Find closes viable goalpose in target trajectory
    // Use std::tuple to return multiple values from a function
    std::tuple<int, int, int> goalXYt = getClosestViableTarget(
        map,
        collision_thresh,
        x_size,
        y_size,
        target_steps,
        target_traj,
        minViableIdx,
        1 // buffer time to account for A* planning time
    );
    int goalX = std::get<0>(goalXYt);
    int goalY = std::get<1>(goalXYt);
    int goalT = std::get<2>(goalXYt);

    std::cout << "Selected goal pose from target trajectory: (" << goalX << ", " << goalY << ") at time " << goalT << std::endl;

    // Reset the hGrid for dijkstra from target to all nodes
    for (int i = 0; i < x_size * y_size; ++i)
    {
        hGrid[i] = std::numeric_limits<int>::max();
    }

    // Calculate time to reach from Sgoal to all nodes using Dijkstra
    runDijkstra(hGrid, map, collision_thresh, x_size, y_size, goalX, goalY);

    // std::cout << "Heuristic Grid (hGrid):" << std::endl;
    // std::cout << std::endl;
    // for (int y = 1; y <= y_size; ++y)
    // {
    //     for (int x = 1; x <= x_size; ++x)
    //     {
    //         int cost = hGrid[GETMAPINDEX(x, y, x_size, y_size)];
    //         if (cost == std::numeric_limits<int>::max())
    //         {
    //             std::cout << "Inf\t";
    //         }
    //         else
    //         {
    //             std::cout << cost << "\t";
    //         }
    //     }
    //     std::cout << std::endl;
    // }

    auto timeDijkstra2Done = std::chrono::high_resolution_clock::now();
    std::cout << "Total time till now: " << std::chrono::duration_cast<std::chrono::duration<double>>(timeDijkstra2Done - tick).count() << " s" << std::endl;

    goalXYtGlobal = goalXYt; // Store globally for use in planner
}

bool isGoal(std::tuple<int, int, int> state, int target_steps, int *target_traj)
{
    int x = std::get<0>(state);
    int y = std::get<1>(state);
    int t = std::get<2>(state);

    if (t < 0 || t >= target_steps)
    {
        return false;
    }

    int targetX = target_traj[t];
    int targetY = target_traj[t + target_steps];

    return (x == targetX && y == targetY);
}

std::tuple<int, int> runAstar(
    int* map,
    int collision_thresh,
    int x_size,
    int y_size,
    int startX,
    int startY,
    int goalX,
    int goalY,
    int target_steps,
    int *target_traj,
    int curr_time,
    std::chrono::high_resolution_clock::time_point tick)
{
    int bestX = 0, bestY = 0;

    // 8-connected grid + stay in place
    int dX[NUMOFDIRS + 1] = {-1, -1, -1, 0, 0, 1, 1, 1, 0};
    int dY[NUMOFDIRS + 1] = {-1, 0, 1, -1, 1, -1, 0, 1, 0};

    // Priority queue for open states
    std::priority_queue<State*, std::vector<State*>, CompareF> openList;

    // Set for closed states
    std::set<std::tuple<int, int, int>> closedSet;

    // Map to store the best g values for each state
    std::unordered_map<std::tuple<int, int, int>, float> gValues;

    // Initialize the start state
    State* startState = new State;
    startState->x = startX;
    startState->y = startY;
    startState->time = curr_time;
    startState->g = 0;
    startState->h = getHeuristic(startX, startY);
    startState->f = startState->g + startState->h;
    startState->parent = nullptr;

    openList.push(startState);
    gValues[std::make_tuple(startX, startY, curr_time)] = startState->g;

    State* goalState = nullptr;

    while (!openList.empty())
    {

        // Print size of open list
        std::cout << "Open list size: " << openList.size() << "\r";

        // Get the state with the lowest f value
        State* currentState = openList.top();
        openList.pop();

        std::tuple<int, int, int> stateTuple = std::make_tuple(currentState->x, currentState->y, currentState->time);

        // Skip if already in closed set
        if (closedSet.count(stateTuple) > 0) {
            continue;
        }

        // Lazy deletion: Skip if this state has a higher g value than the best known g value
        if (gValues.find(stateTuple) != gValues.end() && currentState->g > gValues[stateTuple]) {
            continue;
        }

        // Check if we reached the goal
        if(isGoal(stateTuple, target_steps, target_traj)) {
            State* curr = currentState;
            while(curr->parent != nullptr) {
                bestX = curr->x - curr->parent->x;
                bestY = curr->y - curr->parent->y;
                curr = curr->parent;
            }
            break;
        }

        // Add neighbors to open list
        for (int dir = 0; dir < NUMOFDIRS + 1; dir++)
        {
            int newX = currentState->x + dX[dir];
            int newY = currentState->y + dY[dir];
            int newTime = currentState->time + 1;

            // No point in exploring beyond the target trajectory
            if(newTime > target_steps - 1) {
                continue;
            }

            // Skip if out of bounds
            if (newX < 1 || newX > x_size || newY < 1 || newY > y_size)
            {
                continue;
            }

            // Skip if the new state is an obstacle
            if ((map[GETMAPINDEX(newX, newY, x_size, y_size)] < 0) || (map[GETMAPINDEX(newX, newY, x_size, y_size)] >= collision_thresh))
            {
                continue;
            }

            std::tuple<int, int, int> newStateTuple = std::make_tuple(newX, newY, newTime);

            // Skip if already in closed set
            if (closedSet.count(newStateTuple) > 0)
            {
                continue;
            }

            float newG = getGValue(map, x_size, y_size, currentState->g, currentState->x, currentState->y, dX[dir], dY[dir]);
            float newH = getHeuristic(newX, newY);
            float newF = newG + newH;

            // If this state is already in open list with a better g value, skip
            if (gValues.find(newStateTuple) != gValues.end() && newG >= gValues[newStateTuple])
            {
                continue;
            }

            // Create the new state and add to open list
            State* newState = new State;
            newState->x = newX;
            newState->y = newY;
            newState->time = newTime;
            newState->g = newG;
            newState->h = newH;
            newState->f = newF;
            newState->parent = currentState;

            openList.push(newState);
            gValues[newStateTuple] = newG;
        }

        // Add current state to closed set
        closedSet.insert(std::make_tuple(currentState->x, currentState->y, currentState->time));
        gValues[stateTuple] = currentState->g;
    }

    return std::make_tuple(bestX, bestY);
}


void planner(
    int *map,
    int collision_thresh,
    int x_size,
    int y_size,
    int robotposeX,
    int robotposeY,
    int target_steps,
    int *target_traj,
    int targetposeX,
    int targetposeY,
    int curr_time,
    int *action_ptr)
{
    // Record starting time
    auto tick = std::chrono::high_resolution_clock::now();

    if (isFirstRun)
    {
        initPlanner(map, collision_thresh, x_size, y_size, robotposeX, robotposeY, target_steps, target_traj);
        isFirstRun = false;
    }

    int goalposeX = target_traj[target_steps - 1];
    int goalposeY = target_traj[target_steps - 1 + target_steps];
    // printf("robot: %d %d;\n", robotposeX, robotposeY);
    // printf("goal: %d %d;\n", goalposeX, goalposeY);

    int bestX = 0, bestY = 0; // robot will not move if greedy action leads to collision

    // -------------------------------------------- My Planner ---------------------------------------------
    std::tuple<int, int> bestXY = runAstar(
        map,
        collision_thresh,
        x_size,
        y_size,
        robotposeX,
        robotposeY,
        std::get<0>(goalXYtGlobal),
        std::get<1>(goalXYtGlobal),
        target_steps,
        target_traj,
        curr_time,
        tick);
    bestX = std::get<0>(bestXY);
    bestY = std::get<1>(bestXY);

    // ------------------------------------------------------------------------------------------------------

    robotposeX = robotposeX + bestX;
    robotposeY = robotposeY + bestY;
    action_ptr[0] = robotposeX;
    action_ptr[1] = robotposeY;

    return;
}