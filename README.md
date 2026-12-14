# Swarm Lab

How does unreliable communication affect a drone team's ability to search an area together?

Swarm Lab is a multi-drone research simulator built with PX4 SITL, Gazebo, ROS 2, and OpenCV. Each drone scans the ground with a downward-facing camera, looks for a specified ArUco marker, and shares its findings over a simulated radio network.

![Flight replay showing three drones scanning a field, finding ArUco 23, and returning home](docs/flight.gif)

*Accelerated replay of recorded simulation telemetry. Each colored cell shows which drone saw that patch of ground first.*

## What happened in this run?

Drone 2 spotted marker 23 after **85.2 seconds**. Both teammates received the report about **0.24 seconds** later. All three returned to their launch points. Together, their cameras covered an estimated **288 of 300 m²**.

Coverage is estimated from camera geometry and processed frames over flat ground. Obstacles can obscure parts of the view.

## Run the demo

On a configured Windows workstation with Docker Desktop and the project's Gazebo/PX4 image installed, open `start-gui.cmd`. Select `swarm_field`, enable the X500 cameras, and start the simulator. Choose `aruco_search` with communication enabled.

Change radio range, packet loss, latency, or bandwidth and compare the results. Each run saves its plan, seeds, flight tracks, detection events, and packet delivery logs.

## Research direction

The current planner assigns survey passes before takeoff. During flight, drones use local observations and received messages to coordinate movement and end the search. We plan to compare centralized sequential greedy allocation (SGA) with the distributed Consensus-Based Bundle Algorithm (CBBA) under the same network conditions.

[Experiment guide and model assumptions (in Russian)](README_ArUco.md)
