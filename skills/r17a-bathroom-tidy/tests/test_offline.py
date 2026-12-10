"""真机这条路里不碰硬件的部分：轨迹时间参数化、碰撞检查、规划回归、立躺 / 进杯判定、工作流校验、技能目录。

不需要机械臂、相机、模型接口；只用 URDF 运动学。规划回归用的是 11-25 / 11-26 真机上出过问题的实际位置
（见 docs/lessons.zh.md），改规划器之后先跑这里。

    scripts/py -m unittest discover -s tests          # 或 scripts/check.sh
"""
from __future__ import annotations

import contextlib
import copy
import io
import math
import os
import shutil
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from r1task.real import belief, skill_catalog, skills, vlm, workflow
from r1task.real.link import LIMITS, plan_timing
from r1task.real.motion import Planner
from r1task.real.views import TABLE_Z

P = Planner()
PINK = np.array([-0.309, 0.054])
GREEN = np.array([-0.312, 0.156])
#: 粉杯里已经有牙膏（按 24 cm 高算），绿杯是空的
AVOID = [(PINK, 0.057, TABLE_Z + 0.24), (GREEN, 0.049, TABLE_Z + 0.135)]
SCAN_Q = np.array([0.0, 0.9, 0.0, 0.9, 0.0, -0.6, 0.0])


class TimingTests(unittest.TestCase):
    """link.plan_timing：整条路的时间参数化。"""

    def setUp(self):
        a = SCAN_Q.copy()
        b = a + [0.5, 0, 0, 0, 0, 0, 0]
        c = b + [0, -0.3, 0, 0.3, 0, 0, 0]
        self.pts = [a, *[a + (b - a) * f for f in np.linspace(0.05, 1, 20)], *[b + (c - b) * f for f in np.linspace(0.05, 1, 12)]]
        self.corner, self.end = b, c

    def test_starts_and_ends_exactly_at_rest(self):
        q = plan_timing(self.pts, 0.3)
        np.testing.assert_allclose(q[0], self.pts[0])
        np.testing.assert_allclose(q[-1], self.end)
        dq = np.diff(q, axis=0) / 0.04
        self.assertLess(np.abs(dq[0]).max(), 0.05)
        self.assertLess(np.abs(dq[-1]).max(), 0.05)

    def test_speed_and_acceleration_stay_bounded(self):
        for v in (0.25, 0.35):
            q = plan_timing(self.pts, v)
            dq = np.diff(q, axis=0) / 0.04
            self.assertLessEqual(np.abs(dq).max(), v + 1e-6)
            self.assertLess(np.abs(np.diff(dq, axis=0) / 0.04).max(), 1.6)       # 流式发点时峰值是 25 rad/s²

    def test_slows_down_at_a_corner(self):
        q = plan_timing(self.pts, 0.35)
        dq = np.abs(np.diff(q, axis=0) / 0.04).max(1)
        i = int(np.argmin(np.abs(q - self.corner).sum(1)))
        self.assertLess(dq[min(i, len(dq) - 1)], 0.2)

    def test_short_path_does_not_crash(self):
        q = plan_timing([SCAN_Q, SCAN_Q + 1e-4], 0.3)
        self.assertGreaterEqual(len(q), 2)


class CollisionTests(unittest.TestCase):
    """skills.hand_hits / sweep_ok：手和手臂对杯子、墙、台面。"""

    def test_hand_above_the_cup_is_a_hit(self):
        q = P.reach([*PINK, 0.03], 80)
        self.assertIsNotNone(q)
        self.assertTrue(skills.hand_hits(P, q, AVOID))

    def test_hand_far_from_everything_is_clear(self):
        q = P.reach([-0.20, -0.15, 0.03], 80)
        self.assertIsNotNone(q)
        self.assertFalse(skills.hand_hits(P, q, AVOID))
        self.assertFalse(skills.hand_hits(P, q, None))

    def test_obstacle_with_a_lower_bound_ignores_points_below_it(self):
        q = P.reach([*PINK, 0.03], 80)
        self.assertFalse(skills.hand_hits(P, q, [(PINK, 0.057, TABLE_Z + 0.5, TABLE_Z + 0.45)]))

    def test_sweep_between_scan_poses_is_safe(self):
        self.assertTrue(skills.sweep_ok(P, SCAN_Q, SCAN_Q + [0.5, 0, 0, 0, 0, 0, 0], [AVOID[1]]))
        self.assertTrue(skills.sweep_ok(P, SCAN_Q - [0.5, 0, 0, 0, 0, 0, 0], SCAN_Q - [0.4, 0, 0, 0, 0, 0, 0], AVOID))

    def test_occupied_cup_model_is_taller_than_the_scan_pose_fingertips(self):
        # 扫描位指尖离台面 23.2 cm；杯里有牙膏的杯子按 24 cm 高算（牙膏顶端实际约 20 cm），所以正对它的扫描位在模型里算「碰」。
        # 这是有意保守：换臂型这类大动作不许从插着牙膏的杯子正上方低空掠过。改这两个数之前先看这条
        self.assertFalse(skills.sweep_ok(P, SCAN_Q, SCAN_Q, [AVOID[0]], n=1))

    def test_sweep_into_the_table_or_the_wall_is_rejected(self):
        low = P.reach([-0.25, 0.0, -0.005], 80)
        self.assertFalse(skills.sweep_ok(P, SCAN_Q, low))
        wall = P.reach([-0.20, skills.WALL_Y_MIN - 0.03, 0.10], 45)
        if wall is not None:
            self.assertFalse(skills.sweep_ok(P, SCAN_Q, wall))


class PlanningRegressionTests(unittest.TestCase):
    """真机上出过事的位置：规划结果要保持住。"""

    def test_toothpaste_in_front_of_the_empty_cup(self):
        p = skills.plan_into_cup(P, [-0.116, 0.028], [-0.195, 0.168], 0.20, PINK, 0.096, from_top=(0.03, 0.045, 0.06), grasp_z=0.019)
        self.assertIsNotNone(p)
        self.assertEqual(p["end_tilt"], 0)
        self.assertGreaterEqual(p["into_cup_m"], 0.04)

    def test_brush_lying_against_the_occupied_cup_is_gripped_further_back(self):
        # 11-26 09:35：刷头离杯壁 1.8 cm，夹离刷头 2 cm 处腕部相机盒会顶到杯子 → 要退到 7 cm 以外，原地直接夹
        top, bottom = np.array([-0.255, 0.027]), np.array([-0.161, 0.053])
        bottom = top - (top - bottom) / np.linalg.norm(top - bottom) * 0.185
        foot = PINK - PINK / np.linalg.norm(PINK) * 0.012
        p = skills.plan_into_cup(P, bottom, top, 0.185, foot, 0.096, from_top=(0.02, 0.03, 0.05, 0.07, 0.085), grasp_z=0.014, avoid=AVOID)
        self.assertIsNotNone(p, skills.WHY)
        self.assertGreaterEqual(p["d"], 0.07)
        for q in [p["q_pre"], *p["app"], *p["up"]]:
            self.assertFalse(skills.hand_hits(P, q, AVOID))

    def test_fingertips_never_enter_the_cup(self):
        # 11-24：黑牙刷下半截只有 12 cm ≈ 杯高，按「送到杯底」走，夹爪插进杯口把杯子压倒
        p = skills.plan_into_cup(P, [-0.086, 0.089], [-0.243, 0.154], 0.185, GREEN, 0.096, from_top=(0.075, 0.065, 0.085), grasp_z=0.014)
        self.assertIsNotNone(p)
        self.assertGreaterEqual(P.lowest(p["down"][-1], 0.02), 0.096 + 0.015 - 1e-6)

    def test_stop_height_leaves_room_above_the_cup_floor(self):
        kw = dict(from_top=(0.03, 0.045, 0.06), grasp_z=0.019)
        deep = skills.plan_into_cup(P, [-0.116, 0.028], [-0.195, 0.168], 0.20, PINK, 0.096, stop=0.035, **kw)
        high = skills.plan_into_cup(P, [-0.116, 0.028], [-0.195, 0.168], 0.20, PINK, 0.096, stop=0.055, **kw)
        self.assertLess(high["into_cup_m"], deep["into_cup_m"])

    def test_planning_failure_explains_itself(self):
        # 夹点在底座正下方：够不着。规划不出来时 WHY 里要有每个夹法卡在哪一步
        self.assertIsNone(skills.plan_into_cup(P, [0.02, 0.0], [-0.02, 0.0], 0.185, PINK, 0.096, from_top=(0.02,), grasp_z=0.014))
        self.assertTrue(skills.WHY)

    def test_handwash_release_height_is_verified_in_the_plan(self):
        # 11-26 ep74 / ep75：执行时临时再往下加 1.2 cm 解不出来，一点没放就松手（夹点离台面 16.4 cm）
        plan = skills.plan_stand_at(P, [-0.134, -0.153], [-0.273, -0.187], 0.175, [-0.298, -0.181], from_top=(0.045, 0.055, 0.065),
                                    grasp_z=0.022, plows=(8, 10, 12, 14, 16, 18, 22, 26), hang=1.0, lead=0.01, lower=0.012)
        self.assertIsNotNone(plan)
        q0 = plan["rot"][-1]
        p0 = P.tcp(q0)[0]
        seg = P.line(q0, [p0[0], p0[1], TABLE_Z + plan["L"] + 0.003 - plan["lower"]], step=0.003)
        self.assertIsNotNone(seg)

    def test_rigid_tube_can_be_placed_truly_upright(self):
        # 洗面奶：平常臂型下只能斜 37~41° 触台；换臂型后离竖直 ≤ 3°
        plan = skills.plan_stand_at(P, [-0.152, -0.07], [-0.259, -0.091], 0.12, [-0.32, -0.061], from_top=(0.015, 0.022, 0.03),
                                    grasp_z=0.019, plows=(10, 12, 14, 16, 18, 20, 22, 26), hang=0.0, lead=0.018)
        self.assertIsNotNone(plan)
        self.assertGreater(plan["tilt"], 25)
        up = skills.plan_upright(P, plan, [-0.32, -0.061], AVOID)
        self.assertIsNotNone(up)
        self.assertLessEqual(up["tilt"], 3.0)
        for q in [*up["trans"], *up["down"], *up["back"], *up["up"], *up["home"]]:
            self.assertTrue(((q > LIMITS[:, 0]) & (q < LIMITS[:, 1])).all())
            self.assertFalse(skills.hand_hits(P, q, AVOID))


def _lying(top, bottom, clean=True):
    top, bottom = np.array(top, float), np.array(bottom, float)
    return {"pose": "lying", "xy": (top + bottom) / 2, "top": top, "bottom": bottom, "length": float(np.linalg.norm(top - bottom)), "top_clean": clean}


class PoseDecisionTests(unittest.TestCase):
    """belief.decide_pose：俯拍看不出立躺，靠视差和「立着的只在原位」。"""
    HOME = [-0.30, -0.17]

    def test_far_ends_agree_means_lying(self):
        obs = [_lying([-0.26, -0.078], [-0.166, -0.066]), _lying([-0.264, -0.084], [-0.159, -0.059])]
        self.assertEqual(belief.decide_pose("cleanser", obs, self.HOME)[0], "lying")

    def test_far_ends_disagree_means_standing(self):
        obs = [_lying([-0.397, -0.181], [-0.312, -0.078]), _lying([-0.42, -0.081], [-0.311, -0.099])]
        self.assertEqual(belief.decide_pose("cleanser", obs, self.HOME)[0], "standing")

    def test_single_view_far_from_home_is_treated_as_lying(self):
        # 11-25 22:38：瓶头朝外躺着的洗手液被看成立着，两次都去抓上半截抓空
        seen = {"pose": "standing", "xy": np.array([-0.086, -0.148]), "alt": _lying([-0.2, -0.19], [-0.1, -0.12], clean=False)}
        self.assertEqual(belief.decide_pose("handwash", [seen], self.HOME)[0], "lying")

    def test_single_view_at_home_is_treated_as_standing(self):
        seen = {"pose": "standing", "xy": np.array([-0.31, -0.18]), "alt": _lying([-0.4, -0.25], [-0.3, -0.17], clean=False)}
        self.assertEqual(belief.decide_pose("handwash", [seen], self.HOME)[0], "standing")


class InCupEvidenceTests(unittest.TestCase):
    """belief.in_cup_evidence：一头在杯口圈里 = 进杯了。"""
    CUP = {"visible": True, "upright": True, "rim_c": [318, 324], "rim_l": [281, 321], "rim_r": [356, 321]}

    def tearDown(self):
        belief.VLM_RAW.clear()

    def _see(self, brush):
        belief.VLM_RAW[8] = {"brush_black": brush, "cup_pink": self.CUP}
        return belief.in_cup_evidence(8, "brush_black", "cup_pink")[0]

    def test_leaning_brush_that_looks_horizontal_from_above_is_in_the_cup(self):
        # 11-26 ep70 那张被看图判成「横搭在杯沿上」的图里，大模型指的两头
        self.assertTrue(self._see({"visible": True, "pose": "in_cup", "a": [236, 356], "b": [312, 374], "a_is": "bristles"}))

    def test_brush_lying_beside_the_cup_is_not(self):
        self.assertFalse(self._see({"visible": True, "pose": "lying", "a": [60, 420], "b": [200, 440], "a_is": "bristles"}))

    def test_no_answer_means_no_evidence(self):
        self.assertIsNone(belief.in_cup_evidence(8, "brush_black", "cup_pink")[0])
        self.assertIsNone(self._see({"visible": False, "pose": "unknown", "a": [0, 0], "b": [0, 0], "a_is": "unknown"}))


class VlmGeometryTests(unittest.TestCase):
    def test_stick_mask_spans_exactly_between_the_two_ends(self):
        m = vlm.stick_mask((480, 640), [100, 200], [300, 200], 20)
        vv, uu = np.nonzero(m)
        self.assertEqual((uu.min(), uu.max()), (100, 300))
        self.assertAlmostEqual(vv.max() - vv.min(), 20, delta=2)

    def test_rim_centre_averages_the_two_estimates(self):
        c = vlm.rim_centre({"rim_c": [320, 330], "rim_l": [280, 320], "rim_r": [360, 320]})
        np.testing.assert_allclose(c, [320, 325])

    def test_schema_covers_every_item_and_cup(self):
        self.assertEqual(set(vlm.SCHEMA["required"]), set(vlm.ITEMS) | set(vlm.CUPS))


class WorkflowTests(unittest.TestCase):
    def test_shipped_workflow_is_valid(self):
        self.assertEqual(workflow.validate(workflow.load()), [])

    def test_unsafe_values_are_rejected(self):
        for path, value in ((("items", "cleanser", "force"), 1.2), (("items", "cleanser", "lead"), 0.2), (("items", "handwash", "lower"), 0.1),
                            (("items", "toothpaste", "aim_out"), 0.05), (("settings", "speed"), 0.8), (("settings", "segment"), "yolo")):
            wf = copy.deepcopy(workflow.load())
            d = wf
            for k in path[:-1]:
                d = d[k]
            d[path[-1]] = value
            self.assertTrue(workflow.validate(wf), f"{'.'.join(path)}={value} 应该被拒绝")

    def test_every_ordered_item_is_defined(self):
        wf = workflow.load()
        self.assertTrue(set(wf["order"]) <= set(wf["items"]))


class SkillCatalogTests(unittest.TestCase):
    def test_catalog_matches_code_and_docs(self):
        self.assertEqual(skill_catalog.check(), [])

    def test_failure_reasons_map_to_shared_classes(self):
        from r1task.core.subtask import FAILURES
        for why, cls in (("抓空（夹口合到 0）", "grasp"), ("提起时掉了", "drop"), ("没看到", "perceive"), ("规划不出来：下探 / 提起的直线走不通", "plan"),
                         ("异常：没到位：误差 […]", "collide"), ("没立住", "topple"), ("说不清的原因", "other")):
            self.assertEqual(skill_catalog.fail_class(why), cls)
            self.assertIn(cls, FAILURES)


class RecoveryRuleTests(unittest.TestCase):
    """agent.graph.recover_options：一件没做成之后怎么办。"""

    def setUp(self):
        try:
            from r1task.agent.graph import recover_options
        except ImportError as e:                         # 没装 langgraph 的环境
            self.skipTest(str(e))
        self.opt = recover_options

    def test_action_failure_is_retried_once(self):
        self.assertEqual(self.opt("提起时掉了", 1, 1, True, False)[0], "retry")
        self.assertEqual(self.opt("提起时掉了", 2, 1, True, False), ["give_up"])

    def test_not_seen_or_unplannable_is_deferred_while_other_items_remain(self):
        self.assertEqual(self.opt("没看到", 1, 1, True, False)[0], "later")
        self.assertEqual(self.opt("规划不出来：下探 / 提起的直线走不通", 1, 1, True, False)[0], "later")

    def test_last_item_is_retried_in_place_up_to_three_attempts(self):
        why = "规划不出来：去夹时手会碰到杯子 / 立着的东西"       # 原因里提到杯子，但这是规划问题，要接着试
        self.assertEqual(self.opt(why, 1, 1, False, True)[0], "retry")
        self.assertEqual(self.opt(why, 2, 1, False, True)[0], "retry")
        self.assertEqual(self.opt(why, 3, 1, False, True), ["give_up"])

    def test_an_item_is_deferred_only_once(self):
        self.assertEqual(self.opt("没看到", 1, 1, True, True), ["give_up"])

    def test_toppled_cup_is_not_retried(self):
        self.assertEqual(self.opt("杯子倒了 / 被挪动了", 1, 1, True, False), ["give_up"])
        self.assertEqual(self.opt("粉杯没立着", 1, 1, True, False), ["give_up"])


class SceneTests(unittest.TestCase):
    """config/scene.json：现场和道具的几何。"""

    def test_shipped_scene_is_valid_and_feeds_the_modules(self):
        from r1task.real import items, scene
        self.assertEqual(scene.validate(scene.SCENE), [])
        self.assertEqual(TABLE_Z, scene.SCENE["table_z"])
        self.assertEqual(skills.WALL_Y_MIN, scene.SCENE["walls"]["y_min"])
        self.assertEqual(belief.CUP_GEOM["cup_pink"]["rim_z"], scene.SCENE["cups"]["cup_pink"]["rim_z"])
        self.assertEqual(items.INFO["toothpaste"]["h"], scene.SCENE["items"]["toothpaste"]["h"])
        self.assertEqual(set(vlm.ITEMS), set(scene.ITEMS))

    def test_broken_scene_is_rejected(self):
        from r1task.real import scene
        for path, value in ((("table_z",), 3.0), (("cups", "cup_pink", "r_top"), 0.5), (("items", "cleanser", "description"), ""),
                            (("scan", "sweep"), [[0, 0, 0]]), (("align_to",), {"cleanser": "cup_blue"})):
            s = copy.deepcopy(scene.SCENE)
            d = s
            for k in path[:-1]:
                d = d[k]
            d[path[-1]] = value
            self.assertTrue(scene.validate(s), f"{'.'.join(path)}={value!r} 应该被拒绝")


class PreflightTests(unittest.TestCase):
    def test_preflight_reports_instead_of_crashing_without_hardware(self):
        # scripts/preflight.py 只读不动：没有机械臂、相机、看板、模型密钥时也要逐项给出结论，而不是抛异常
        import importlib.util
        spec = importlib.util.spec_from_file_location("preflight", Path(__file__).resolve().parents[1] / "scripts" / "preflight.py")
        pf = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pf)
        rows = pf.collect(call_model=False)
        self.assertGreaterEqual(len(rows), 8)
        for status, name, detail in rows:
            self.assertIn(status, (pf.OK, pf.WARN, pf.FAIL))
            self.assertTrue(name and detail)
        self.assertIn("workflow", [name for _, name, _ in rows])


class PackTests(unittest.TestCase):
    def test_bathroom_pack_sequences_reference_existing_subtasks(self):
        from r1task.core.subtask import load_pack
        pack = load_pack("bathroom")
        for name, seq in pack.sequences.items():
            self.assertTrue(set(seq) <= set(pack.subtasks), name)
        for st in pack.subtasks.values():
            self.assertTrue(set(st.needs) <= set(pack.subtasks), st.id)


if __name__ == "__main__":
    unittest.main()


class SiteProfiles(unittest.TestCase):
    """scripts/site.py：新建场地、切过去、记忆地图跟着走；单独一份测试目录，不碰仓库里的 sites/。"""

    def setUp(self):
        import importlib.util, tempfile
        spec = importlib.util.spec_from_file_location("site_tool", Path(__file__).resolve().parents[1] / "scripts" / "site.py")
        self.site = importlib.util.module_from_spec(spec); spec.loader.exec_module(self.site)
        self.tmp = Path(tempfile.mkdtemp())
        self.site.ROOT = self.tmp
        self.site.SITES = self.tmp / "sites"
        self.env = {k: v for k, v in os.environ.items() if k not in ("R1_SCENE", "R1_WORKFLOW", "R1_MEMORY")}

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_new_use_and_memory_path(self):
        (self.tmp / "config").mkdir()
        for f in ("scene.json", "workflow.json", "wrist_camera.json"):          # 复制来源
            (self.tmp / f).write_text("{}")
            shutil.copy(self.tmp / f, self.tmp / "config" / f)
        os.environ.update(self.env)
        os.environ["R1_SCENE"], os.environ["R1_WORKFLOW"] = str(self.tmp / "scene.json"), str(self.tmp / "workflow.json")
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(self.site.main(["new", "lab2"]), 0)
        for f in ("scene.json", "workflow.json", "wrist_camera.json"):
            self.assertTrue((self.tmp / "sites" / "lab2" / "config" / f).is_file(), f)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(self.site.main(["use", "lab2"]), 0)
        lines = dict(l.strip().removeprefix("export ").split("=", 1) for l in out.getvalue().splitlines() if "=" in l)
        self.assertEqual(lines["R1_SCENE"], '"%s"' % (self.tmp / "sites" / "lab2" / "config" / "scene.json"))
        self.assertIn("state/memory/sites/lab2.json", lines["R1_MEMORY"])

    def test_memory_map_follows_r1_memory(self):
        """R1_MEMORY 指到哪，整理时读的就是哪份记忆地图。"""
        import subprocess
        env = dict(self.env, R1_MEMORY=str(self.tmp / "other.json"), PYTHONPATH=str(Path(__file__).resolve().parents[1] / "src"))
        got = subprocess.run([sys.executable, "-c", "from r1task.real import world; print(world.MEMORY)"],
                             capture_output=True, text=True, env=env).stdout.strip()
        self.assertEqual(got, str(self.tmp / "other.json"))
