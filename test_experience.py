import hashlib
import io
import json
from pathlib import Path
import shutil
import tempfile
import unittest

import numpy as np
from PIL import Image

from box import fk, rot
from experience import recall, record
from examples.weigh import led
from examples.weigh.strategy import observe, previous_runs, recommend, stable_net
from settings import ROOT


class Experience(unittest.TestCase):
    def test_original_six_sites(self):
        # Digest from the ordered 120 joint targets in the archived demo/b2.json
        # segments, excluding the speed field. No dependency on private logs.
        targets = json.loads((ROOT / "examples/weigh/reference.json").read_text())["b2"]
        packed = json.dumps(targets, separators=(",", ":")).encode()
        self.assertEqual(
            hashlib.sha256(packed).hexdigest(),
            "021e97b1435ba35fcaea82ff7bd864d666f669e9541f7b1522eac89d88d6a2b7",
        )
        arm = json.loads((ROOT / "config/wheeled.json").read_text())["arms"]["left"]
        self.assertEqual(len(targets), 120)
        for q, x in zip(targets[6::20], [670, 675, 669, 673, 666, 678], strict=True):
            position, rotation = fk(q, arm)
            np.testing.assert_allclose(position * 1000, [x, 266, 780], atol=1e-4)
            np.testing.assert_allclose(rotation, rot("y", np.deg2rad(73)), atol=1e-7)

    def test_record_recall_and_transfer(self):
        with tempfile.TemporaryDirectory() as tmp:
            station = ("weigh", "desktop", "aluminium-a")
            first = record(
                *station,
                "completed",
                "Confirmed on scale",
                dict(batches=[[4, 8], [5, 18]]), device="202", scene="a",
                root=tmp
            )
            record(
                *station,
                "partial",
                "Unreliable reading",
                dict(batches=[[1, 19]]),
                root=tmp
            )
            record(
                "sort", "desktop", "aluminium-a", "completed", "Rotated part", root=tmp
            )
            self.assertEqual(len(recall(root=tmp)), 3)
            self.assertEqual(len(recall(*station, root=tmp)), 2)
            prior = previous_runs("desktop", "aluminium-a", device="202", scene="a", root=tmp)
            self.assertEqual(prior, [[[4, 8], [5, 18]]])
            self.assertEqual(recommend(prior=prior)["picks"], 9)
            for profile, setup in [
                ("wheeled", "aluminium-a"),
                ("desktop", "b"),
                ("desktop", None),
            ]:
                self.assertFalse(previous_runs(profile, setup, device="202", scene="a", root=tmp))
            shared = Path(tmp) / "examples/weigh/cases"
            shared.mkdir(parents=True)
            shutil.copy(first, shared)
            self.assertEqual(len(recall(*station, root=tmp)), 2)

    def test_measured_and_predicted_are_distinct(self):
        self.assertEqual(recommend()["action"], "sample")
        self.assertEqual(recommend([(1, 0.16)])["picks"], 11)
        prior = [[(16, 16.76), (2, 19.42)]]
        self.assertEqual(recommend(prior=prior)["picks"], 16)
        d = observe([16.78, 16.76, 16.76], 16, prior=prior)
        self.assertEqual(d["action"], "dose")
        self.assertEqual(d["picks"], 2)
        self.assertEqual(d["net_g"], 16.76)
        self.assertNotEqual(d["predicted_g"], 19.42)
        self.assertEqual(
            observe([19.42] * 3, 2, batches=[(16, 16.76)])["action"], "in_range"
        )
        # Counts respond to measured yield, not the historical 16+2 example.
        self.assertEqual(recommend([(4, 12)], prior=prior)["picks"], 2)
        self.assertEqual(
            recommend(target_g=10, tolerance_g=1, prior=[[(2, 2)]])["picks"], 9
        )

    def test_unstable_zero_and_overweight(self):
        for values in (
            [19.42],
            ["18.89", "19.42", "19.42"],
            ["19.4?"] * 3,
            [np.nan] * 3,
        ):
            self.assertEqual(observe(values, 1)["action"], "read_again")
        self.assertAlmostEqual(stable_net([6.32] * 3, tare_g=-0.06), 6.38)
        self.assertEqual(observe([-0.09] * 3, 0)["action"], "check_tare")
        self.assertEqual(observe([-0.09] * 3, 0, tare_g=-0.09)["action"], "sample")
        self.assertEqual(recommend([(4, 8), (3, 8)])["action"], "inspect_pick")
        self.assertEqual(recommend([(3, 17.5)])["action"], "smaller_pick")
        for g in (18, 22):
            self.assertEqual(recommend([(8, g)])["action"], "in_range")
        self.assertEqual(recommend([(8, 22.01)])["action"], "overweight")


class Display(unittest.TestCase):
    @staticmethod
    def digits(code, negative=False):
        a = np.zeros((43, 110, 3), np.uint8)
        if negative:
            a[24:27, 31:37] = [0, 240, 200]
        encoding = {digit: s for s, digit in led.GLYPHS.items()}
        for x, digit in zip((47, 62, 77, 92), code):
            for bit, (dx, y) in zip(encoding[digit], led.SEGMENTS):
                if bit == "1":
                    a[y - 1 : y + 2, x + dx - 1 : x + dx + 2] = [0, 240, 200]
        return a

    def test_sign_and_missing_glyphs(self):
        self.assertEqual(led.read(self.digits("-009")), "-0.09")
        self.assertEqual(led.read(self.digits("4312", True)), "-43.12")
        self.assertEqual(led.read(self.digits(" 000")), "0.00")
        self.assertIsNone(stable_net([led.read(self.digits("1 32"))] * 3))

    def test_stream_tail_with_partial_frame(self):
        def jpeg(text):
            frame = io.BytesIO()
            Image.fromarray(self.digits(text)).save(
                frame, format="JPEG", quality=99, subsampling=0
            )
            return frame.getvalue()

        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "display.stream"
            p.write_bytes(jpeg("1000") * 15 + jpeg("1942") * 19 + jpeg("1100")[:240])
            readings = [led.read(a) for a in led.latest(p, (0, 0, 110, 43))]
            self.assertEqual(readings, ["19.42"] * 3)
            self.assertEqual(stable_net(readings), 19.42)
