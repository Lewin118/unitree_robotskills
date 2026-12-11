# G1-D shirt folding

[中文](README.zh.md) · [Agent instructions](SKILL.md)

Fold a flat short-sleeved shirt with two Dex1 grippers. The operator starts the local control service. An image-capable agent chooses cloth landmarks in the head view and checks contact with the wrist views. The service projects the landmarks onto the calibrated tabletop and previews both arms before execution.

## Install

Use Linux and Python 3.10 or later with the Unitree SDK's Cyclone DDS prerequisites. Create a virtual environment in this directory and install the skill.

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
mkdir -p local
cp assets/config/scene.example.json local/scene.json
cp .env.example .env
```

Obtain the G1-D with Dex1 model, including its meshes, from [Unitree ROS](https://github.com/unitreerobotics/unitree_ros/tree/9f64f72886f224f1b9fb040aac9fa80c68864c99/robots/g1_d_description). Set `model.urdf` to `g1_d_with_dex1_1.urdf`; paths in the scene file resolve relative to that file. Keep the supplied mesh directory beside the URDF. Check the model against the installed hardware.

## Site calibration

1. Lock the base and lift at the working height. Fill the model's non-arm reference positions for that setup. Continuous wheel angles use radians. Measure both lift axes and the waist. Specify the finger geometry that envelopes the working aperture. Confirm the DDS interface and topic mapping for the G1-D with internal Dex1.
2. Set each wrist-to-TCP rigid transform using the centre between the gripper pads. With the robot in its verified table-grasp orientation, record the two TCP orientations in base-frame XYZ Euler radians in `grasp_rpy_rad`. Record the measured open and cloth-holding motor positions in left/right order. Set the tolerance to match the measured gripper response.
3. With the head and base fixed, mark at least four widely spaced points on the horizontal table. Measure their base-frame XY in metres and their normalized coordinates on the **left half** of the head stereo feed. Fit the planar homography from UV to XY, for example with `cv2.findHomography(uv, xy)`. Check it at a fifth point. Set the table Z, rectangular usable XY bounds and TCP height above the table for cloth contact. Verify open-pad clearance on the actual grippers.
4. Fill in the camera server address. Check the three image labels against the physical cameras before folding. Start with both hands open in a clear ready posture. The service records that posture for the return after relocation.

## Run

```bash
bash g1d check-env
bash g1d serve --real
```

After the operator types `START`, use another terminal in the skill directory for `bash g1d fold observe`. Follow [the folding sequence](references/TASK_FOLD_CLOTH.md) and [the action contract](references/API.md). Review [operation and stop handling](safety.md). Image files appear under the local `runs/` directory. The service binds to loopback.

Run offline tests with `python3 -m unittest discover -s tests`. The linked demo shows an earlier real-robot run of the folding strategy. The independent service uses live geometric targets and requires site validation.
