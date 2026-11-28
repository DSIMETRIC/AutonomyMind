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
