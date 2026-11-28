# Physical Model Integration Framework — phase 1
Declarative JSON registry with SHA-256 verification of the primary local asset, provenance fields, supported backend and kinematic profile checks, explicit ENU/FLU frames and topic declarations. The read-only VehicleAdapter protocol is an extension point, not a connected adapter. Registry entries are simulation-only and never authorize motion. Import does not download, execute, parse SDF/URDF, check transitive assets, verify legal rights, or certify physics. Backend names are accepted declarations, not installed drivers. PX4, Isaac, CARLA and MuJoCo drivers remain pending.

From repository root, Python 3.11+:
```bash
export PYTHONPATH=src
python3 -m autonomymind_runtime.cli models draft-reference /tmp/drone-model.json
python3 -m autonomymind_runtime.cli models import /tmp/drone-model.json
python3 -m autonomymind_runtime.cli models list
python3 -m autonomymind_runtime.cli models inspect gazebo-multirotor-reference
python3 -m autonomymind_runtime.cli models validate gazebo-multirotor-reference
```
For older host Python use the Python 3.12 Docker runtime, mounting a writable registry and using the image's bundled asset tree. No launch or actuator command is exposed. Reference manifest limits and declared interfaces are illustrative and must be verified against the actual simulator. Next: structured asset parser, dependency lock, live ROS2 adapter, sensor/frame tests, dynamics and RTA gate.

## Phase 2 — manifest-driven Gazebo launch preparation
`models inspect-asset PATH` inventories SDF/URDF links, joints, masses, sensors, plugins and explicit odometry topics. It does not infer safe physical limits or parse Xacro. `models prepare-launch ID --model-name NAME --output DIR` validates the registered digest and creates a self-contained world copy, read-only bridge and Compose configuration. The directory must not already exist. Only a single SDF world with no includes/URI assets, allowlisted plugin filenames and a named dynamic model with explicit odometry is accepted. Plugin allowlisting is not a security sandbox; use reviewed assets only. No command bridge is generated. This is launch preparation, not automatic process execution or physics validation.

```bash
python3 -m autonomymind_runtime.cli models inspect-asset simulation/gazebo/worlds/multirotor_reference.sdf
python3 -m autonomymind_runtime.cli models prepare-launch gazebo-multirotor-reference --model-name drone --output /tmp/pmif-drone
docker compose -p pmif-drone -f /tmp/pmif-drone/compose.json up -d
```
The image autonomymind/gazebo:dev must be built separately. Observe odometry with domain 84 in the bridge container. The experimental airborne drone can fall before any controller setpoint; this is not a hover test. Live telemetry adapter, sensor bridges, dynamics validation, RTA and execution gate remain pending.

## Physics dependency preflight
The generated Gazebo launch command checks each allowlisted SDF plugin against installed Harmonic shared libraries and runs ldd before starting gz sim. Missing/unresolved libraries block startup. This check is not a loader/class ABI or motor configuration test; inspect Gazebo logs after startup. The multicopter controller filename is corrected to gz-sim-multicopter-control-system. Regenerate the manifest and launch bundle after the asset digest changes. Use a fresh output directory and stop the old project first.

### ROS vendor dependency discovery
The first preflight incorrectly rejected installed libraries in ROS Jazzy's nested gz_sim_vendor prefix (operator observed Gazebo 8.15.0). Discovery now includes environment plugin/library paths, AMENT prefixes and ROS vendor lib directories, reports search roots and distinguishes missing libraries from unresolved loader dependencies. Rebuild the Gazebo image; existing v2 bundles already call the preflight and need not be regenerated. Version-flexible filename discovery is not ABI validation. Rerun pending.

## Experimental actuator characterization
The default launch remains read-only. Explicit --control-probe generates a Twist bridge from the declared controller namespace/subtopic and a profile-gated simulator-only probe. The reference starts on the ground at (0,3,0.08), separated from the rover. The probe checks fresh odometry, attitude, speed and a local envelope during vertical rise/hold/descent. This is a fixed characterization protocol, not a planner or RTA execution gate. No DDS reservations, independent watchdog or verified fallback are included. Zero velocity is not disarm or guaranteed safe landing. Use only in the isolated reviewed reference world; stop the entire simulation after the probe. No physical hardware. Regenerate the asset digest and launch bundle. Live test pending.
