import unittest
import numpy as np
import geometry as geo
import score_physical_completion as scorer


class ClearanceTest(unittest.TestCase):
    def setUp(self):
        self.t = np.array([[0,1,2]], dtype=np.int64)
        self.p = np.array([[0,0,0],[1,0,0],[0,1,0]], dtype=float)

    def overlap(self, q):
        return geo.projected_overlap(self.p, self.t, q, self.t)

    def test_clear_and_blocked(self):
        self.assertEqual(self.overlap(self.p+[0,0,.1]), 0.)
        self.assertEqual(self.overlap(self.p+[2,0,-.5]), 0.)
        self.assertAlmostEqual(self.overlap(self.p+[0,0,-.8]), .8)
        self.assertAlmostEqual(self.overlap(self.p[::-1].copy()+[0,0,-.8]), .8)

    def test_clipped_triangle(self):
        # z = -x in the nut face; extremum on the edge of the other triangle.
        q = np.array([[-1.,.25,1.],[2.,.25,-2.],[-1.,.5,1.]])
        self.assertAlmostEqual(self.overlap(q), .75)

    def test_bad_mesh(self):
        with self.assertRaises(ValueError):
            self.overlap(np.full_like(self.p,np.nan))

    def test_obstruction_invariant_to_pose(self):
        t = self.t
        m = ((self.p+[0,0,120.],t),(self.p,t))
        b = [2,3,4,0,1,0,0]
        n = [2,3,4-.1193,0,1,0,0]
        self.assertAlmostEqual(geo.obstruction(m,b,n),.7)


class TimingTest(unittest.TestCase):
    def test_band_and_failure(self):
        w = {'turned':True}
        for b, grip, mm, accepted in [(False,w,0,False), (True,None,None,False),
                (True,{'turned':False},None,False),(True,w,.04,True),(True,w,0.,True),
                (True,w,.243,False),(True,w,.041,False)]:
            self.assertEqual(scorer.decide(b,grip,mm)[0],accepted)
        with self.assertRaises(ValueError):
            scorer.decide(True,w,float('nan'))

    def test_do_not_judge_the_landing(self):
        def sample(k, left, right):
            c = dict(body_held=left,nut_held=right,relative_turn_rad=.8,relative_rise_m=.001,
                     rotation_witness=True)
            return k,k/12,dict(criteria=c, objects=dict(anchor=dict(pose=[]),nut=dict(pose=[])))
        e = dict(first_off_tick=3, axial_observation=False)
        for a,b in [(False,True),(True,False),(False,False),(True,True)]:
            frames = [sample(1,True,True),sample(2,a,b),sample(3,True,True),sample(4,True,True)]
            self.assertEqual(scorer.last_controlled(frames,e)['tick'],2 if a and b else 1)
            axial = dict(e, axial_observation=True)
            self.assertEqual(scorer.last_controlled(frames,axial)['tick'],3)
        self.assertIsNone(scorer.last_controlled([sample(4,True,True)],e))


if __name__ == '__main__':
    unittest.main()
