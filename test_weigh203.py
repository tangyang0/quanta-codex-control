import unittest

import numpy as np
from weigh203 import check_policy, prepare, sequence, speed_report
from planning import path, validate
from settings import profile


class SpeedTests(unittest.TestCase):
    def setUp(self):
        self.c = profile(name="desktop")
        self.c.update(weigh_policy="desktop")
        self.q = [0, .2, -.17, .08, 0, 0]

    def test_required_speed(self):
        p = sequence(self.q * 2, 1, "move_box", [("cross", [self.q])])
        p["parts"][0][1][0][0] = .04
        self.assertEqual(prepare(p,self.c)["parts"][0][1][0][0], .145)
        self.assertEqual(prepare(dict(p,name="return_box"),self.c)["parts"][0][1][0][0], .15)
        self.assertIs(prepare(dict(p,task="other"),self.c)["parts"],p["parts"])
        for host in ("", "new-desktop"):
            self.assertEqual(prepare(p, dict(self.c, hostname=host)), prepare(p, self.c))
        with self.assertRaises(ValueError):
            prepare(p,dict(self.c,profile="wheeled"))

    def test_continuous(self):
        targets=[[x,*self.q[1:]] for x in (.15,.32,.48,.7)]
        p=sequence(self.q*2,0,"approach",[("open",.19),("free",targets)])
        validate(p,self.c)
        steps=p["parts"][1][1]
        arm=dict(self.c["arms"]["left"], base_xyz=[0]*3,base_rpy=[0]*3)
        y=path(np.array(self.q),steps,arm)
        slow=path(np.array(self.q),[(.105,q) for q in targets],arm)
        self.assertLess(len(y),len(slow))
        self.assertLessEqual(np.abs(np.diff(y,axis=0)).max()*200,1.120001)
        self.assertLessEqual(np.abs(np.diff(y,2,axis=0)).max()*40000,3.91)
        self.assertFalse(speed_report(np.c_[np.arange(len(y))/200,y],arm,[.3])["below_90pct"])

    def test_previous_203_commands(self):
        p=dict(name="carry",arm=1,start=self.q*2,parts=[["carry",[[.06,self.q]]]])
        self.assertEqual(prepare(p,dict(self.c,weigh_policy="weigh203"))["parts"][0][1][0][0],.145)
        self.assertIs(prepare(p,self.c),p)
        self.assertIs(prepare(dict(p,name="jog"),self.c)["parts"], p["parts"])
        with self.assertRaises(ValueError):
            prepare(dict(p,task="weigh",parts=[["typo",[[.1,self.q]]]]),self.c)

    def test_observation_boundaries(self):
        from weigh203 import continuous
        p=sequence(self.q*2,0,'dose',[('align',[self.q]),('pick1',[self.q]),
                                     ('pinch',0),('carry1',[self.q]),('drop',.2)])
        blocks=continuous(p['parts'])
        self.assertEqual([s[0] for s in blocks],['align+pick1','pinch','carry1','drop'])
        self.assertEqual([v for v,_ in blocks[0][1]],[.3,.053])

class Desktop202Tests(unittest.TestCase):
    def setUp(self):
        self.c = dict(profile(name="desktop"), weigh_policy="weigh202",
                      planner="trajectory_planning")
        self.q = [0]*6

    def rates(self, run, phase, arm=1, n=1):
        p = dict(name=run,arm=arm,parts=[[phase,[[.012,self.q]]*n]])
        return [v for v,_ in prepare(p,self.c)["parts"][0][1]]

    def test_last_run(self):
        self.assertEqual(self.rates("five","hover",0),[.3])
        self.assertEqual(self.rates("fine","pick",0,7)[-1],.053)
        self.assertEqual(max(self.rates("single","carry",0,10)),.3)
        self.assertEqual(self.rates("align","align"),[.043])
        self.assertEqual(self.rates("carry_right","carry_right"),[.145])
        self.assertEqual(self.rates("pour","pour"),[.054])
        self.assertEqual(self.rates("finish_pour","finish_pour"),[.029])
        self.assertEqual(self.rates("jog","carry_right"),[.012])
        p=sequence(self.q*2,1,"return_box",[("cross",[self.q])])
        self.assertEqual(prepare(p,self.c)["parts"][0][1][0][0],.15)

        with self.assertRaises(ValueError):
            check_policy(dict(self.c,planner=None))

    def test_speed_in_arm_frame(self):
        rows = np.c_[np.arange(41)/200, np.zeros((41,10))]
        rows[:21,9] = 1
        report = speed_report(rows,self.c["arms"]["right"],[.145])
        self.assertTrue(report["below_90pct"])
        self.assertEqual(report["hold_s"], .1)
