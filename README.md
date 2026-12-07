# Robotics Algorithms

Three core robotics algorithms written from scratch in Python with NumPy: **localisation and mapping**, **multi-robot path planning** and **robotic sorting**.

## Multi-robot path planning (Cooperative A*)
`multi_robot_astar.py`

Four robots cross a grid with obstacles without ever being in the same cell at the same time.

![Four robots planning collision-free paths](images/multi_robot_paths.png)

- Each robot searches in **space and time**, so a search node is a cell plus a time step, and waiting in place is a valid move.
- Robots plan one after another and write every step into a shared **reservation table**. Later robots treat a reserved cell as blocked at that moment.
- A robot only finishes at its goal if it can stay there, and its goal stays reserved after it arrives so the others route around it.
- I tested 200 random layouts and found no two robots in the same cell at the same time.

```
python multi_robot_astar.py          random layout
python multi_robot_astar.py 7        repeatable layout (seed 7)
```

## EKF-SLAM
`ekf_slam.py`

Simultaneous Localisation And Mapping with an **Extended Kalman Filter**. A robot drives and measures the range and bearing to three landmarks, and the filter estimates the robot's pose and the landmark positions together.

- **Predict:** a unicycle motion model moves the robot, and the motion Jacobian G spreads the uncertainty.
- **Update:** the measurement Jacobian H and the Kalman gain K correct both the robot and the landmarks.
- Each landmark starts as unknown (very large uncertainty) and is placed from its first measurement. Angles are wrapped to the range of -pi to pi.

```
python ekf_slam.py
```

## Potato and stone sorting conveyor
`conveyor_sorting_sim.py`

A simulation of an optical sorter. 1000 objects ride a conveyor, about 1 in 10 of them a stone. At the end of the belt a rotating paddle arm works out the angle to each stone with `atan2`, swings to it and knocks it away. The paddle swings faster when more stones are on the belt. The output reports stones rejected, stones missed and potatoes passed. Typical runs reject around 90% of stones. The misses happen when two objects arrive together and the paddle can only reach the front one.

```
python conveyor_sorting_sim.py
```

## Next improvements

- Path planning: also block robots from swapping cells head-on, and choose the planning order by priority.
- EKF-SLAM: run a full trajectory over many time steps and plot the estimate against the true path.
- Conveyor: add a camera model with detection errors, so a vision system decides what is a stone.

## Setup

```
pip install numpy matplotlib
```

## Author

**Leo de Swardt** · Robotics and AI graduate · [GitHub](https://github.com/Leo-deSwardt) · [LinkedIn](https://www.linkedin.com/in/leo-de-swardt-14a83b422)
