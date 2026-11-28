# Multirotor physical reference (experimental)

Four dynamic rotor links, motor thrust systems, velocity controller and observed odometry. No teleportation or gravity disable. Initial airborne pose at 3 m is a simulation fixture, not a takeoff demonstration. Controller parameters and plugin loading are unvalidated. No autonomous flight gate, watchdog, reservation integration or flight planner is provided in this first model commit. Do not send commands to physical hardware. Start only in isolated Gazebo. A falling model or controller initialization failure is a failed experiment, not evidence of flight.

Build gazebo and use compose.yaml plus compose.drone-reference.yaml. Check simulator logs for plugin initialization and odometry before any movement test. No flight claim until an observed closed-loop test passes.
