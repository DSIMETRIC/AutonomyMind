# Reported workstation validation

Evidence below is from operator-provided command outputs, not independently reproduced CI or certification. All experiments are separate reference runs on one Linux workstation.

| Experiment | Reported result |
|---|---|
| DDS mission replay | PASS, 3/3 synthetic tasks, 4 members, 1 reassignment, 1 revoked offer, 1 rejected completion |
| Shared World DDS | PASS, ingestion, semantic separation, provenance, expiry |
| Kinematic fleet, after planner fix d543c9f | 3/3 tasks, 97 steps, 1.76903383085207 m minimum sampled peer clearance, 0 reference guard rejections |
| Local ONNX training and export | synthetic-utility-ranker v1, SHA-256 ae8a7bf333e4bf73720ba22ff5bd716a112aea123b3820f9b092c1acf9b5cf6a |
| ONNX coordinator trace | Four model advice events, including survey reassignment; final probe metrics not supplied |
| Gazebo fleet RTA | PASS, stationary rover and drone accepted; excessive rover displacement and drone descent rejected |
| Gazebo sensor-world | PASS, 8 returns, world revision 8, changed A* route, first segment reference_checks_passed |
| Gazebo collaborative perception | PASS, revision 187, rover 9 cells, drone 8, shared 4, union 13, drone additional 4 |

The last experiment increases occupied-cell evidence relative to rover-only by 4/9 (44.4%), not total environmental coverage. Vehicles were stationary; the drone was static. No autonomous simultaneous physical motion, certified safety, LLM/VLM execution or road fleet deployment is demonstrated. Full unit-suite result was not supplied; two reported groups of four tests passed.

Single-goal collaborative planning: reported revision 1156, 9 local cells, 13 union, 4 remote additions, identical routes and zero invalidated cells. No collaborative route benefit demonstrated for this goal. Subsequent benchmark PASS: revision 170, 42 goals, 27 unchanged, 1 no shared route, 8 local unreachable, 6 alternate routes; 9 local cells, 4 remote additions. No motion or RTA assessment.

DDS reservation probe: operator-reported PASS, 3 members, 1 initial conflict, 3 scheduled and 3 revised, 0 remaining geometric conflicts, stale revision and incomplete batch rejected, expiry observed. Synthetic proposals, no C++ RTA or motion. Standalone pilot output not supplied.

Integrated stationary preview: operator-reported PASS after float64 conversion fix a8a3383. Two zero-delay reservations and two accepted C++ assessments, rover (0,0,0) to (1,0,0), drone (0,0,3) to (1,0,3), duration 2 s each. No motion; coverage incomplete.

Rover execution gate: operator-reported PASS, target_reached, displacement 0.5106645324759902 m, 12 pulses, stationary_final true, no physical hardware. Static drone; watchdog/bridge failure injection not performed.

Collaborative navigation preview: operator-reported PASS after lease fix 3cf4477, world revision 17, four remote additional cells, reservation revision 1, reference-rover-v1 accepted, no motion and incomplete coverage.

Dynamic execution: operator-reported PASS (a2a5a51), 24 cycles, final (0.7541202373365906,0.1334373024653758,-6.831478136866598e-08), goal (1,0), distance 0.27975412664811705 m, net displacement 0.7658347380798527 m, stationary final, incomplete coverage, no physical hardware. No obstacle bypass demonstrated.

Obstacle avoidance first attempt (ce8bc26): operator-reported failure to reach target, sensor_or_settle_stop, 59 cycles, 1.9280649254 m net displacement, 1.9418198015 m sampled path, 1.3766226768 m minimum forward scan, 4.0787197644 m remaining, stationary final. All 59 cycles had remote additional evidence and different local/shared routes. Consistent with the existing 1.4 m scan gate; not a successful bypass or proof of collision-free motion.

Obstacle avoidance second attempt (7dfc657): operator-reported failure before movement, shared route or local candidate unavailable, 0 cycles, 6 m remaining, minimum forward scan 3.3002016544 m, stationary final. Goal blockage suspected given the expanded envelope, but no detailed planner diagnostics were recorded.

Obstacle avoidance third attempt (47e1e94): operator-reported failure after 42 cycles, missing fresh occupied evidence from at least one source, final (1.1623035029,0.2909557697,-6.8862e-8), goal (7,0), remaining 5.8449427415 m. No specific source identified. No bypass demonstrated.

Obstacle avoidance fourth attempt (f6f8e9c): operator-reported PASS, target (7,0), final (6.8649952658,0.2610795636,-6.9712e-8), error 0.2939197455 m, 447 cycles, sampled path 10.602742874 m, minimum forward scan 2.276035786 m, 447 cycles with additional remote evidence, 36 with different local/shared routes, stationary final. Incomplete coverage; static drone, no independent contact audit or executed local-only comparison.

PMIF operator report (294bd85): generated Gazebo world and read-only ROS bridge delivered drone odometry (world_enu, drone/base_link, sim time 11.8 s, z 0.6749990135 m, zero twist). Not a hover PASS. Gazebo reported missing shared library gz-sim-multicopter-velocity-control-system. The corrected library name and dependency preflight require rerun.

PMIF operator report (2b5dc5a): all six required plugin libraries resolved; native Gazebo discovery showed one Twist subscriber and four Actuators subscribers. No publishers observed on either topic. Interface discovery only, no thrust or flight demonstrated.
