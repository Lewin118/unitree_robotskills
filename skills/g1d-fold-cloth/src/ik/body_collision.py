"""Preview moving links against the deployment's URDF collision geometry."""

from itertools import product
from pathlib import Path

import numpy as np


class CollisionCheck:
    def __init__(self, kin, scene):
        import pinocchio as pin

        self.kin = kin
        self.scene = scene
        self.geometry = pin.buildGeomFromUrdf(
            kin.model,
            scene["model"]["urdf"],
            pin.GeometryType.COLLISION,
            package_dirs=[str(Path(scene["model"]["urdf"]).parent), *kin.package_dirs],
        )
        objects = self.geometry.geometryObjects
        if not any("dex1" in obj.name.lower() for obj in objects):
            raise ValueError("G1-D URDF must include Dex1 collision geometry")
        arm_joints = set()
        for idx, name in enumerate(kin.model.names):
            if any(w in name for w in ("shoulder", "elbow", "wrist", "dex1")):
                arm_joints.add(idx)
        self.arm_objects = [i for i, obj in enumerate(objects) if obj.parentJoint in arm_joints]
        for i in self.arm_objects:
            for j, other in enumerate(objects):
                a, b = objects[i].parentJoint, other.parentJoint
                if i == j or (j in self.arm_objects and j < i) or a == b:
                    continue
                if kin.model.parents[a] == b or kin.model.parents[b] == a:
                    continue
                self.geometry.addCollisionPair(pin.CollisionPair(i, j))
        self.data = self.geometry.createData()
        self.boxes = {}
        for i in self.arm_objects:
            shape = objects[i].geometry
            shape.computeLocalAABB()
            self.boxes[i] = np.array(list(product(*zip(shape.aabb_local.min_, shape.aabb_local.max_))))

    def check(self, q):
        kin = self.kin
        if kin._pin.computeCollisions(
            kin.model,
            kin.data,
            self.geometry,
            self.data,
            kin._configuration(q),
            True,
        ):
            raise ValueError("fold path intersects robot collision geometry")
        low, high = self.scene["workspace_xy_m"]
        for i, box in self.boxes.items():
            pose = self.data.oMg[i]
            corners = box @ pose.rotation.T + pose.translation
            if (
                corners[:, 2].min() < self.scene["table_z_m"]
                and np.all(corners[:, :2].max(axis=0) >= low)
                and np.all(corners[:, :2].min(axis=0) <= high)
            ):
                raise ValueError("fold path intersects calibrated table")
