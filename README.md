# CS 491/691: Final Project

This project automates the complete takeoff and precision landing workflow for a simulated MiniHawk drone (ArduPlane) in Gazebo using AprilTag visual feedback. It is based on the https://github.com/robowork/aerial_robotics repository and demonstrates full mission autonomy from arming through GPS waypoint navigation to precision landing.

## Project Overview

The system orchestrates a multi-stage autonomous mission:

1. **Initialization** → Arm the drone and enter GUIDED mode
2. **Takeoff** → Climb to 10 m altitude
3. **Navigation** → Execute preloaded AUTO mission waypoints to reach the landing site GPS coordinate
4. **Detection** → Wait for stable AprilTag detection from the onboard camera
5. **Alignment** → Switch to QLOITER, center over the tag
6. **Descent** → Descend while maintaining tag center until low altitude
7. **Landing** → Trigger QLAND for automatic touchdown

## Prerequisites

All dependencies are pre-installed in a Docker container, a Dockerfile with necessary configurations should be created. 

## Running the Automated Mission

Execute the main mission script:

```bash
rosrun aerial_robotics auto.py
```

## Mission Files and Configuration

- **[auto.py](auto.py)** – Main mission orchestrator; implements the full state machine
- **[waypoint_monitor.py](waypoint_monitor.py)** – real-time monitoring tool

