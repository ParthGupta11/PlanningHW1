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

// Hash function for std::tuple<int, int, int>
namespace std {
    template <>
    struct hash<std::tuple<int, int, int>> {
        std::size_t operator()(const std::tuple<int, int, int>& key) const {
            std::size_t h1 = std::hash<int>()(std::get<0>(key));
            std::size_t h2 = std::hash<int>()(std::get<1>(key));
            std::size_t h3 = std::hash<int>()(std::get<2>(key));
            return h1 ^ (h2 << 1) ^ (h3 << 2);
        }
    };
}

#define GETMAPINDEX(X, Y, XSIZE, YSIZE) ((Y-1)*XSIZE + (X-1))

#if !defined(MAX)
#define	MAX(A, B)	((A) > (B) ? (A) : (B))
#endif

#if !defined(MIN)
#define	MIN(A, B)	((A) < (B) ? (A) : (B))
#endif

#define NUMOFDIRS 8

struct State {
    int x, y, time; // state of the node
    float g; // g values
    float h; // heuristic values
    float f; // f values
    State *parent; // pointer to parent node
    // bool operator>(const State& otherState) const { return f < otherState.f; }
};

struct CompareF {
    bool operator()(const State* a, const State* b) const {
        return a->f > b->f; // lowest f at the top
    }
};

float getHeuristic(int x, int y, int goalX, int goalY){
    return 10 * static_cast<float>(sqrt((x - goalX) * (x - goalX) + (y - goalY) * (y - goalY)));
}

float getGValue(float predG, int predX, int predY, int dX, int dY){
    float cost = (dX == 0 && dY == 0) ? 1 : 1; // 0.5 for staying in place, 1 for moving
    return predG + cost;
}

float getGValue(int* map, int x_size, int y_size, float predG, int predX, int predY, int dX, int dY){
    int newx = predX + dX;
    int newy = predY + dY;
    float newCost = map[GETMAPINDEX(newx, newy, x_size, y_size)];
    return predG + newCost;
}


void planner(
    int* map,
    int collision_thresh,
    int x_size,
    int y_size,
    int robotposeX,
    int robotposeY,
    int target_steps,
    int* target_traj,
    int targetposeX,
    int targetposeY,
    int curr_time,
    int* action_ptr
    )
{
    // 8-connected grid
    // int dX[NUMOFDIRS] = {-1, -1, -1,  0,  0,  1, 1, 1};
    // int dY[NUMOFDIRS] = {-1,  0,  1, -1,  1, -1, 0, 1};

    // Add the option to stay in place
    int dX[NUMOFDIRS+1] = {-1, -1, -1,  0,  0,  1, 1, 1, 0};
    int dY[NUMOFDIRS+1] = {-1,  0,  1, -1,  1, -1, 0, 1, 0};

    // for now greedily move towards the final target position,
    // but this is where you can put your planner

    int goalposeX = target_traj[target_steps-1];
    int goalposeY = target_traj[target_steps-1+target_steps];
    // printf("robot: %d %d;\n", robotposeX, robotposeY);
    // printf("goal: %d %d;\n", goalposeX, goalposeY);

    int bestX = 0, bestY = 0; // robot will not move if greedy action leads to collision

    // ------------------------------------------- GREEDY PLANNER -------------------------------------------
    // double olddisttotarget = (double)sqrt(((robotposeX-goalposeX)*(robotposeX-goalposeX) + (robotposeY-goalposeY)*(robotposeY-goalposeY)));
    // double disttotarget;
    // for(int dir = 0; dir < NUMOFDIRS; dir++)
    // {
    //     int newx = robotposeX + dX[dir];
    //     int newy = robotposeY + dY[dir];

    //     if (newx >= 1 && newx <= x_size && newy >= 1 && newy <= y_size)
    //     {
    //         if ((map[GETMAPINDEX(newx,newy,x_size,y_size)] >= 0) && (map[GETMAPINDEX(newx,newy,x_size,y_size)] < collision_thresh))  //if free
    //         {
    //             disttotarget = (double)sqrt(((newx-goalposeX)*(newx-goalposeX) + (newy-goalposeY)*(newy-goalposeY)));
    //             if(disttotarget < olddisttotarget)
    //             {
    //                 olddisttotarget = disttotarget;
    //                 bestX = dX[dir];
    //                 bestY = dY[dir];
    //             }
    //         }
    //     }
    // }
    // ------------------------------------------------------------------------------------------------------


    // -------------------------------------------- My Planner ---------------------------------------------
    State *s0 = new State;
    int timestamp = curr_time;
    s0->x = robotposeX;
    s0->y = robotposeY;
    s0->time = timestamp;
    s0->g = 0;
    s0->h = getHeuristic(robotposeX, robotposeY, goalposeX, goalposeY);
    s0->f = s0->g + s0->h;
    s0->parent = nullptr;


    // Create a priority queue to store the open list
    std::priority_queue<State*, std::vector<State*>, CompareF> open;

    // Create a map to store state -> best_g_value mapping for open list
    std::unordered_map<std::tuple<int, int, int>, float> openStatesGs;

    // Add the initial state to the open list
    open.push(s0);
    openStatesGs[std::make_tuple(s0->x, s0->y, s0->time)] = s0->g;

    // Create a set to store the closed list
    std::set<std::tuple<int, int, int>> closed;

    while(!open.empty()) {
        // Print the size of the open list
        std::cout << "Open list size: " << open.size() << "\r";

        // Get the state with the lowest f value
        State* state = open.top();
        open.pop();

        // std::cout << "Expanding node: (" << state->x << ", " << state->y << "), time: " << state->time << ", g: " << state->g << ", h: " << state->h << ", f: " << state->f << std::endl;

        // Skip if it closed already
        std::tuple<int, int, int> stateTuple = std::make_tuple(state->x, state->y, state->time);
        if (closed.count(stateTuple) > 0) {
            // print that we are continuing
            // std::cout << "Node already in closed list, skipping..." << std::endl;
            continue;
        }

        // Lazy deletion: Skip if this state has a higher g value than the best known g value
        if (openStatesGs.find(stateTuple) != openStatesGs.end() && state->g > openStatesGs[stateTuple]) {
            // print that this is lazy deletion
            // std::cout << "Node has higher g value than best known g value, skipping..." << std::endl;
            continue;
        }

        // Break if we reached the goal
        // int curGoalposeX = target_traj[target_steps+(curr_time-state->time)-1];
        // int curGoalposeY = target_traj[target_steps+(curr_time-state->time)-1+target_steps];
        int curGoalposeX = goalposeX;
        int curGoalposeY = goalposeY;
        if(state->x == curGoalposeX && state->y == curGoalposeY) {
            // Reconstruct the path
            State* curr = state;
            while(curr->parent != nullptr) {
                bestX = curr->x - curr->parent->x;
                bestY = curr->y - curr->parent->y;
                curr = curr->parent;
            }
            break;
        }

        // Add the state to the closed list
        closed.insert(stateTuple);

        // Expand the state (consider staying in place as well)
        for(int dir = 0; dir < NUMOFDIRS; dir++) {
            int newx = state->x + dX[dir];
            int newy = state->y + dY[dir];
            int newtime = state->time + 1;

            // std::cout << "Trying successor: (" << newx << ", " << newy << "), time: " << newtime << std::endl;

            // Skip if new state is out of bounds
            if (newx < 1 || newx > x_size || newy < 1 || newy > y_size || newtime > target_steps){
                // std::cout << "Out of bounds, skipping..." << std::endl;
                continue;
            }

            // Skip if new state is an obstacle
            if(
                (map[GETMAPINDEX(newx,newy,x_size,y_size)] < 0)
                || (map[GETMAPINDEX(newx,newy,x_size,y_size)] >= collision_thresh)
            ){
                // std::cout << "Collision detected, skipping..." << std::endl;
                continue;
            }

            // Skip if state is already in closed list
            std::tuple<int, int, int> newStateTuple = std::make_tuple(newx, newy, newtime);
            if (closed.count(newStateTuple) > 0) {
                // std::cout << "Successor already in closed list, skipping..." << std::endl;
                continue;
            }

            // Check if the new state is in the open list
            // Update its g value if the new g value is better
            if(openStatesGs.find(newStateTuple) != openStatesGs.end()) {
                // float newG = getGValue(map, x_size, y_size, state->g, state->x, state->y, dX[dir], dY[dir]);
                float newG = getGValue(state->g, state->x, state->y, dX[dir], dY[dir]);
                if(newG < openStatesGs[newStateTuple]) {
                    // std::cout << "Successor in open list with worse g value, updating g value..." << std::endl;
                    openStatesGs[newStateTuple] = newG;
                    // The rest of the code will add a duplicate state with better g value to the open list
                }
                else {
                    // The new g value is not better. Don't add to open list
                    // std::cout << "Successor in open list with better or equal g value, skipping..." << std::endl;
                    continue;
                }

            }

            // Create the new state
            State* newState = new State;
            newState->x = newx;
            newState->y = newy;
            newState->time = newtime;
            // newState->g = getGValue(map, x_size, y_size, state->g, state->x, state->y, dX[dir], dY[dir]);
            newState->g = getGValue(state->g, state->x, state->y, dX[dir], dY[dir]);
            newState->h = getHeuristic(newx, newy, curGoalposeX, curGoalposeY);
            newState->f = newState->g + newState->h;
            newState->parent = state;

            // Add the new state to the open list
            open.push(newState);
            openStatesGs[newStateTuple] = newState->g;
            // std::cout << "Successor added to open list." << std::endl;
        }
    }

    // ------------------------------------------------------------------------------------------------------
    robotposeX = robotposeX + bestX;
    robotposeY = robotposeY + bestY;
    action_ptr[0] = robotposeX;
    action_ptr[1] = robotposeY;

    return;
}