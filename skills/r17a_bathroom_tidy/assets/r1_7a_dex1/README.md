# R1-7a + Dex1-1 + wrist camera model

`r1_7a_dex1.urdf` is the kinematic model used by the planner (`src/r1task/common/kin.py`) and drawn by the dashboard. Units: m, rad. The environment variable `R1_URDF` selects another model for the planner only; the dashboard always draws the shipped URDF and meshes.

| Part | Source | Changes |
| --- | --- | --- |
| `base_link`, `Link1`–`Link7`, joints `J1`–`J7` | The R1-7a description in [unitree_ros](https://github.com/unitreerobotics/unitree_ros) (`robots/r1_7a_description`) | Joint conventions follow the URDF shipped with [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk) (R1_Robotic_Arm V1.2), so a joint vector here is the one the SDK takes: J4 turns about −x over [0, π], J6 spans ±0.785 |
| `dex1_base_link`, the two finger links and joints, the camera link and `Camera.STL` | Unitree's Dex1-1 gripper URDF | Mounted on the Link7 flange (gripper x along Link7 −y); the mimic constraint between the fingers is removed, both prismatic joints run 0 (closed) to 0.041 (open), 80 mm maximum jaw opening |
| `tcp`, `wrist_camera_link` | Added here | `tcp`: between the finger pads, 0.110 m out from the gripper base. `wrist_camera_link`: the camera's optical mount; the measured mounting correction is in `config/wrist_camera.json` |

The meshes are visual only. Collision checking in the planner uses outline points of the fingers, palm, camera housing and arm links (`src/r1task/real/motion.py`), not these meshes.
