import unittest
from unittest.mock import patch
import numpy as np
from settings import profile
from vendor_path import prepare, HZ


class PourContinuity(unittest.TestCase):
    @patch("vendor_path.require_spacing")
    def test_rounded_path_is_checked_and_played(self, spacing):
        c = profile(name="desktop")
        names = c["arms"]["right"]["joint_names"]
        start = np.zeros(12)
        steps = [(.029, [a, b, 0, 0, 0, 0]) for a, b in
                 [(.08, .02), (.16, .05), (.24, .09)]]
        def verify(cfg, _, targets):
            self.assertGreater(len(targets), len(steps))
            return [dict(names=names, points=[[0,*a[6:]], [1,*b[6:]]])
                    for a,b in zip([start]+targets,targets)]
        with patch("vendor_path.query", side_effect=verify):
            block, = prepare(c,start,"right",[steps])
        y = block[:,7:]
        np.testing.assert_allclose(y[[0,-1]], [start[6:],steps[-1][1]])
        self.assertTrue((block[:,1:7] == 0).all())
        self.assertTrue((np.diff(y[:,0]) > 0).all())
        self.assertLess(abs(np.diff(y,2,axis=0)).max()*HZ**2, 3.91)
        with patch("vendor_path.query", side_effect=RuntimeError("blocked")):
            with self.assertRaisesRegex(RuntimeError, "blocked"):
                prepare(c,start,"right",[steps])

    @patch("vendor_path.require_spacing")
    def test_both_arms_match_whole_block_path(self, spacing):
        from planning import path
        c = profile(name="desktop")
        for side, sl in (("left",slice(0,6)), ("right",slice(6,12))):
            arm = c["arms"][side]
            start = np.zeros(12)
            groups = [[(.1,[x,x*x,0,0,0,0]) for x in xs]
                      for xs in ((.03,.06,.09),(.07,.04,.01))]
            def verify(cfg, _, targets):
                return [dict(names=arm["joint_names"], points=[[0,*a[sl]],[1,*b[sl]]])
                        for a,b in zip([start]+targets,targets)]
            with patch("vendor_path.query",side_effect=verify):
                blocks = prepare(c,start,side,groups)
            q = start[sl]
            for block, steps in zip(blocks,groups,strict=True):
                expected = path(q,steps,arm,c["motion"])
                np.testing.assert_allclose(block[:,1:][:,sl],expected,atol=1e-10)
                q = np.array(steps[-1][1])

    def test_historical_timing_for_both_directions(self):
        import json
        from settings import ROOT
        from examples.weigh import transfer
        from planning import path
        from weigh203 import motion_blocks, prepare as policy

        starts = json.loads((ROOT / "examples/weigh/starts.json").read_text())
        cfg = dict(profile(name="desktop"), weigh_policy="desktop")
        arm = cfg["arms"]["right"]
        for mode, label in (("pour", "tilt"), ("return", "upright")):
            start = starts[mode]
            with patch.object(transfer, "current", return_value=start), \
                 patch.object(transfer, "parts", []), patch.object(transfer, "save"), \
                 patch.object(transfer, "act") as act, patch("sys.argv", ["demo",mode]), \
                 patch("builtins.print"):
                transfer.main()
            original = act.call_args_list[0].args[1]
            self.assertEqual(len(original), 26)
            raw = [[.3, q.tolist()] for _, q in original]
            plan = dict(name=mode, task="weigh", arm=1, parts=[[label,raw]])
            parts = policy(plan, cfg)["parts"]
            q = np.array(start[6:])
            (_, steps), = motion_blocks(parts, q, arm)
            np.testing.assert_allclose([v for v,_ in steps], [v for v,_ in original], atol=1e-12)
            bounds = profile(name="wheeled")["arms"]["right"]
            np.testing.assert_allclose(path(q,steps,bounds), path(q,original,bounds), atol=1e-10)

    def test_legacy_turns_join_only_inside_one_direction(self):
        from weigh203 import motion_blocks, prepare as policy
        cfg = dict(profile(name="desktop"), weigh_policy="desktop")
        q = [0.] * 6
        def leg(name, angle):
            return [name, [[.1,[angle,*q[1:]]]]]
        parts = [leg("tilt25",.01), leg("tilt55",.02), leg("tilt75",.03),
                 leg("finish84",.04), leg("tilt40",.02), leg("tilt0",0),
                 ["release",.25], leg("withdraw",.01)]
        plan = dict(name="pour", task="weigh", arm=1, parts=parts)
        prepared = policy(plan,cfg)["parts"]
        blocks = motion_blocks(prepared,q,cfg["arms"]["right"])
        self.assertEqual([len(s) if isinstance(s,list) else s for _,s in blocks],
                         [4,2,.25,1])
        self.assertEqual([s[1] for s in blocks[0][1]], [p[1][0][1] for p in parts[:4]])
