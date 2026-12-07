"""Collision-free navigation for several robots with Cooperative A*.

Four robots share a 16 x 10 grid with random obstacles. Each robot plans
with A* in space AND time, so a node is (cell, time step) and "wait" is a
valid move. Robots plan one after another and every planned (cell, time)
goes into a shared reservation table. Later robots treat reserved cells as
blocked at that moment, so no two robots are ever in the same cell at the
same time. A robot that has arrived keeps its goal cell reserved so others
route around it.

Run:  python multi_robot_astar.py          random layout
      python multi_robot_astar.py 7        repeatable layout (seed 7)
      python multi_robot_astar.py 7 --save also save the plot as a PNG
"""
import sys
import numpy as np
import matplotlib
if "--save" in sys.argv:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import random
from queue import PriorityQueue

args = [a for a in sys.argv[1:] if a != "--save"]
if args:
    random.seed(int(args[0]))

GRID_W = 16
GRID_H = 10
NUM_OBS = 6
NUM_ROBOTS = 4
MAX_TIME = 100

grid = np.zeros((GRID_W, GRID_H))

# ------------------------
# Place obstacles
# ------------------------

obstacles = []

while len(obstacles) < NUM_OBS:
    x = random.randint(0, GRID_W-1)
    y = random.randint(0, GRID_H-1)

    if grid[x,y] == 0:
        grid[x,y] = 1
        obstacles.append((x,y))

# ------------------------
# Start & Goal positions
# ------------------------

starts = []
goals = []

for i in range(NUM_ROBOTS):

    while True:
        s = (random.randint(0,15), random.randint(0,9))
        if grid[s] == 0 and s not in starts:
            break

    while True:
        g = (random.randint(0,15), random.randint(0,9))
        if grid[g] == 0 and g != s and g not in goals:
            break

    starts.append(s)
    goals.append(g)

# ------------------------
# Heuristic
# ------------------------

def heuristic(a,b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

# ------------------------
# Reservation table
# ------------------------

reservations = {}

# ------------------------
# Cooperative A*
# ------------------------

def cooperative_astar(start, goal):

    open_set = PriorityQueue()
    open_set.put((0, start, 0))

    came_from = {}
    gscore = {(start,0):0}

    while not open_set.empty():

        _, current, time = open_set.get()

        # only stop at the goal if the robot can then stay there safely
        if current == goal and not any((goal, t) in reservations for t in range(time, MAX_TIME + 2)):
            path = []
            node = (current,time)

            while node in came_from:
                path.append(node[0])
                node = came_from[node]

            path.append(start)
            return path[::-1]

        for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(0,0)]:  # include wait

            neighbor = (current[0]+dx,current[1]+dy)
            new_time = time + 1
            if new_time > MAX_TIME:
                continue

            if not (0 <= neighbor[0] < GRID_W and
                    0 <= neighbor[1] < GRID_H):
                continue

            if grid[neighbor] == 1:
                continue

            if (neighbor,new_time) in reservations:
                continue

            new_cost = gscore[(current,time)] + 1

            node = (neighbor,new_time)

            if node not in gscore or new_cost < gscore[node]:

                gscore[node] = new_cost
                priority = new_cost + heuristic(neighbor,goal)

                open_set.put((priority,neighbor,new_time))
                came_from[node] = (current,time)

    return []

# ------------------------
# Plan robots sequentially
# ------------------------

paths = []

for i in range(NUM_ROBOTS):

    path = cooperative_astar(starts[i], goals[i])
    paths.append(path)

    for t,pos in enumerate(path):
        reservations[(pos,t)] = True

    # once arrived, the robot parks on its goal for the rest of the run
    if path:
        for t in range(len(path), MAX_TIME + 2):
            reservations[(path[-1],t)] = True

# ------------------------
# Visualization
# ------------------------

plt.figure(figsize=(10,6))

# grid
for x in range(GRID_W+1):
    plt.plot([x,x],[0,GRID_H],'k',linewidth=0.5)

for y in range(GRID_H+1):
    plt.plot([0,GRID_W],[y,y],'k',linewidth=0.5)

# obstacles
for obs in obstacles:
    plt.gca().add_patch(plt.Rectangle(obs,1,1))

# paths
for i,path in enumerate(paths):

    xs = [p[0]+0.5 for p in path]
    ys = [p[1]+0.5 for p in path]

    plt.plot(xs,ys,linewidth=2,label=f"Robot {i+1}")

# start & goal
for i in range(NUM_ROBOTS):

    sx,sy = starts[i]
    gx,gy = goals[i]

    plt.scatter(sx+0.5,sy+0.5,marker='o',s=120)
    plt.scatter(gx+0.5,gy+0.5,marker='s',s=120)

    plt.text(sx+0.5,sy+0.5,f"S{i+1}",ha='center',va='center')
    plt.text(gx+0.5,gy+0.5,f"G{i+1}",ha='center',va='center')

plt.xlim(0,GRID_W)
plt.ylim(0,GRID_H)

plt.title("Collision-Free Multi-Robot Cooperative A* Navigation")
plt.legend()
plt.gca().set_aspect('equal')

if "--save" in sys.argv:
    plt.savefig("multi_robot_paths.png", dpi=120, bbox_inches="tight")
else:
    plt.show()
