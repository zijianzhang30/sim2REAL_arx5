import unittest
from unittest.mock import patch
import score_physical_completion as sc
from skill_feedback import guide_for, verified_feedback


def sample(lo=.01, hi=.002, n=2, angle=0, joint=False):
    return dict(required_books=2, boundary_reference_book="both_books",
                upper_book_containment_required=True, lower_book_in_target=lo>=-1e-9,
                footprint_boundary_margin_m=dict(lower_book=lo, upper_book=hi),
                books_in_target=n, common_rotation_progress_deg=angle,
                simultaneous_push_witness=joint)


class Placement(unittest.TestCase):
    def test_diagnostics(self):
        for angle in (0, 25, 168, 343.53, 360, 365):
            for joint in (False, True):
                self.assertTrue(sc.book_placement(sample(angle=angle,joint=joint))['final_inside'])
    def test_edges(self):
        self.assertTrue(sc.book_placement(sample(lo=-1e-9, hi=0))['final_inside'])
        for c in [sample(lo=-.001,n=1),sample(hi=-.00001,n=1),sample(lo=-1,hi=-1,n=0)]:
            self.assertFalse(sc.book_placement(c)['final_inside'])
    def test_conflicts(self):
        for c in [sample(hi=-1),sample(n=1),sample(hi=float('nan')),sample(n=True),
                  dict(sample(),upper_book_containment_required=False)]:
            with self.assertRaises(ValueError):
                sc.book_placement(c)
    def test_guide(self):
        self.assertIn("final placement",guide_for(sc.BOOKS,'native success'))
        self.assertEqual("x",guide_for("L1-04","x"))
    def test_reject_eval(self):
        with self.assertRaises(ValueError):
            verified_feedback('/run/result.json',dict(phase="eval2",status="verified"))
    def test_other_tasks(self):
        for task in ('L3-02','L2-02','L1-04','L2-01'):
            for score in (True,False):
                with patch.object(sc.v4,'score_file',return_value=dict(task=task,physical_completion=score)):
                    self.assertIs(sc.score_file('result.json')['physical_completion'],score)

