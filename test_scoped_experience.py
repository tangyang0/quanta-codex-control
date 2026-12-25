from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from experience import Execution, curate, match, recall, record, save, scene_key, session_scope
from examples.weigh import strategy


class ScopedExperience(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.scope = dict(profile="desktop", setup="metal-a", scene="v1")

    def note(self, **options):
        args = dict(task="weigh", outcome="completed", lesson="verified",
                    facts={"batches": [[3, 4.5]]}, root=self.root, **self.scope)
        return record(**(args | options))

    def prior(self, **changes):
        return strategy.previous_runs(root=self.root, **(self.scope | changes))

    def test_context_and_curated_library(self):
        path = self.note()
        self.assertTrue(curate(path.stem, root=self.root).exists())
        self.assertEqual(self.prior(), [[[3, 4.5]]])
        path.unlink()
        self.assertEqual(self.prior(), [[[3, 4.5]]])
        self.assertEqual(self.prior(device="203"), [[[3, 4.5]]])
        for key, value in (("profile", "wheeled"),
                           ("setup", "other"), ("scene", "v2"),
                           ("scene", None), ("scene", "*")):
            self.assertFalse(self.prior(**{key: value}))
        self.assertFalse(match("pour", root=self.root, **self.scope)["reusable"])

    def test_scene_revision(self):
        scene = dict(tool="g1", material="al", calibration="r1", layout="box-a")
        self.note(scene=scene)
        self.assertTrue(self.prior(scene=dict(reversed(list(scene.items())))))
        for key in scene:
            self.assertFalse(self.prior(scene=scene | {key: "changed"}))
        self.assertIsNone(scene_key({"tool": "g1"}))

    def test_failure_and_recovery(self):
        self.note()
        self.note(outcome="partial", profile="wheeled")
        self.assertTrue(self.prior())
        self.note(outcome="failed")
        self.assertFalse(self.prior())
        self.note(facts={"batches": [[1, 2], [2, 1]]})
        self.assertFalse(self.prior())
        self.note(facts={"batches": [[2, 2.3]]})
        self.assertEqual(self.prior(), [[[2, 2.3]]])

    def test_legacy_and_broken_notes(self):
        path = self.note(scene=None)
        path.with_name("corrupt.json").write_text("{")
        with self.assertRaises(ValueError):
            curate(path.stem, root=self.root)
        with patch("sys.stderr"):
            self.assertFalse(self.prior())
            self.assertEqual(len(recall(root=self.root)), 1)

    def test_controller_alone_cannot_prove_weighing(self):
        run = Execution(dict(profile="desktop", device_id="202"),
                        dict(name="batch", task="weigh", setup="metal-a",
                             scene="v1", device="203"), "session")
        run.event("action", "pick")
        run.event("end", "batch")
        case = run.finish()
        self.assertNotIn("device", case)
        path = save(case, root=self.root)
        self.assertFalse(self.prior())
        with self.assertRaises(ValueError):
            curate(path.stem, root=self.root)

    def test_session_scope_cannot_mix_scenes(self):
        self.note(kind="execution", facts={"session": "s"})
        self.assertEqual(session_scope("s", "weigh", root=self.root), self.scope)
        self.note(kind="execution", scene="v2", facts={"session": "s"})
        with self.assertRaises(ValueError):
            session_scope("s", "weigh", root=self.root)

    def test_live_weight_and_offline_separation(self):
        args = ["strategy", "--profile", "desktop",
                "--setup", "metal-a", "--scene", "v1", "--picks", "8",
                "--readings", "9.71", "9.72", "9.72", "--target-g", "10",
                "--tolerance-g", "0.5"]
        def archive(*a, **kw):
            return record(*a, root=self.root, **kw)
        with patch.object(strategy, "record", side_effect=archive), \
                patch.object(strategy, "previous_runs", return_value=[]), patch("builtins.print"):
            with patch("sys.argv", args):
                strategy.main()
            self.assertFalse(self.prior())
            with patch("sys.argv", args + ["--live"]):
                strategy.main()
        self.assertEqual(self.prior(), [[[8, 9.72]]])
        self.assertEqual(strategy.recommend(prior=self.prior(), target_g=10,
                                            tolerance_g=0.5)["picks"], 8)


class AutoContext(unittest.TestCase):
    def test_shared_class_and_moved_tray(self):
        from experience_context import Context
        config = dict(profile="desktop", tool="G1", calibration="v1")
        first = dict(name="dose", task_description="铝颗粒定量称重")
        with patch("experience_context.front_layout", side_effect=[[[10, 20]], [[15, 20]]]) as read:
            ctx = Context(config)
            a = ctx.resolve(first)
            self.assertEqual(a["task"], "weigh")
            self.assertEqual(a, ctx.resolve(dict(task="weigh", name="tilt")))
            b = ctx.resolve(dict(first, new_scene=True))
            self.assertEqual(read.call_count, 2)
            self.assertEqual(a["setup"], b["setup"])
            self.assertNotEqual(a["scene"], b["scene"])
            self.assertNotIn("device", a)
        with tempfile.TemporaryDirectory() as root:
            note = record(**a, outcome="completed", lesson="method", root=root)
            self.assertEqual(match(**b, root=root)["method_ids"], [note.stem])
            self.assertTrue(match(**b, root=root)["revalidate"])

    def test_material_change_and_missing_data(self):
        from experience_context import Context
        ctx = Context(dict(profile="desktop", tool="G1", calibration="v1"))
        with patch("experience_context.front_layout", return_value=[[10, 20]]):
            a = ctx.resolve(dict(task_description="铝颗粒称重"))
            b = ctx.resolve(dict(task_description="镁铌合金称重"))
            self.assertNotEqual(a["setup"], b["setup"])
            c = ctx.resolve(dict(task_description="金属颗粒称重"))
            self.assertEqual(c["setup"], "unknown")
        with patch("experience_context.front_layout", return_value=None):
            d = ctx.resolve(dict(task_description="铝颗粒称重", new_scene=True))
            self.assertEqual(d["scene"], "unknown")
            self.assertEqual(ctx.resolve(dict(task="weigh"))["scene"], "unknown")

    def test_trays_and_occlusion(self):
        from PIL import Image, ImageDraw
        from experience_context import tray_layout
        img = Image.new("RGB", (320, 180), "teal")
        draw = ImageDraw.Draw(img)
        self.assertIsNone(tray_layout(img))
        for x in (70, 130, 200):
            draw.rectangle((x, 75, x+48, 136), fill="white")
        self.assertIsNotNone(tray_layout(img))
        draw.rectangle((130, 75, 178, 136), fill="black")
        self.assertIsNone(tray_layout(img))

    def test_older_identifiers_are_ignored(self):
        import json
        with tempfile.TemporaryDirectory() as root:
            path = record("weigh", "desktop", "s", "completed", "ok",
                          {"batches": [[2, 1.4]]}, device="ignored", scene="a", root=root)
            case = json.loads(path.read_text())
            self.assertNotIn("device", case)
            path.write_text(json.dumps(dict(case, device="legacy-unit")))
            self.assertEqual(strategy.previous_runs("desktop", "s", scene="a", root=root),
                             [[[2, 1.4]]])
            self.assertNotIn("device", json.loads(curate(path.stem, root=root).read_text()))
