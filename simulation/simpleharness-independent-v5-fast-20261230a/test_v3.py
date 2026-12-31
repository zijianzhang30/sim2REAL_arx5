import unittest
import math
from physical_v3 import (decision,evaluate,CUP,NUT,CAP,BOOK,PUSH,FLAGS)


def cup():
    def obj(h):
        return dict(pose=[0,0,h,1,0,0,0],bench_force_n=.3,pair_forces={'lower_cup':.2},
                    fingers={'left':[0,0],'right':[0,0]},angular_velocity=[.44,0,0],
                    linear_velocity=[.03,0,0])
    return dict(process_constraints_satisfied=True,constraint_violations=[],
                process_flags=list(FLAGS),objects=dict(lower_cup=obj(.88),upper_cup=obj(.904)),
                criteria=dict(nested=True,cup_on_cup_support=True,collider_clearance_m=-.00003))


P=dict(cup_contact_tolerance=.0015,centre_xy=[0.,0.],centre_tolerance_m=.04,
       min_pair_support_n=.06867,min_bench_support_n=.13734)


def nut(off,turn):
    return dict(objects=dict(anchor={'pose':[0,0,0,1,0,0,0]},nut={'corners':[[0,0,.1]]}),
                criteria=dict(body_held=True,nut_held=True,tip_clearance_m=.002,
                nut_detached=off,rotation_witness=turn,
                relative_turn_rad=.1 if turn else 0.,relative_rise_m=.00011))


def cups(n=7):
    return [(k,k/12,cup())for k in range(n)]


def rescore_nut(sequence):
    frames=[(k,k/12,nut(off,turn))for k,(off,turn)in enumerate(sequence)]
    return decision(NUT,all(sequence[-1]),evaluate(NUT,{},frames))


class PhysicsTests(unittest.TestCase):
    def test_static_pose_beats_noisy_velocity(self):
        self.assertTrue(decision(CUP,False,evaluate(CUP,P,cups())))
    def test_native_stop_remains_valid(self):
        self.assertTrue(decision(CUP,True,evaluate(CUP,P,cups(1))))
    def test_too_short(self):
        self.assertFalse(decision(CUP,False,evaluate(CUP,P,cups(6))))
    def test_gap(self):
        seq=cups()
        seq[-1]=(6,.85,cup())
        self.assertFalse(decision(CUP,False,evaluate(CUP,P,seq)))
    def test_all_gates_continuous(self):
        for change in (lambda m:m.update(process_flags=[]),
                       lambda m:m['criteria'].update(nested=False),
                       lambda m:m['objects']['lower_cup'].update(bench_force_n=0),
                       lambda m:m['objects']['upper_cup']['fingers'].update(right=[.2,0]),
                       lambda m:m['objects']['upper_cup'].update(pair_forces={'lower_cup':.01}),
                       lambda m:m.update(constraint_violations=['drop']),
                       lambda m:m['objects']['upper_cup']['pose'].__setitem__(0,.0011),
                       lambda m:m['objects']['lower_cup'].update(pose=[0,0,.88,math.cos(.011),math.sin(.011),0,0])):
            seq=cups()
            change(seq[3][2])
            self.assertFalse(decision(CUP,False,evaluate(CUP,P,seq)))
    def test_off_centre(self):
        self.assertFalse(decision(CUP,False,evaluate(CUP,dict(P,centre_xy=[0,.041]),cups())))
    def test_no_credit_after_drop_and_regrasp(self):
        self.assertFalse(rescore_nut([(False,False),(True,False),(True,True)]))
    def test_before_and_during_separation(self):
        self.assertTrue(rescore_nut([(False,True),(True,True)]))
        self.assertTrue(rescore_nut([(False,False),(True,True)]))
    def test_still_attached_or_reversed(self):
        self.assertFalse(rescore_nut([(False,True),(False,True)]))
        self.assertFalse(rescore_nut([(False,True),(True,False)]))
    def test_invalid_data_do_not_count(self):
        for seq in ([],[(1,0,nut(False,True)),(3,.1,nut(True,True))]):
            with self.assertRaises(ValueError):
                evaluate(NUT,{},seq)
        with self.assertRaises(ValueError):
            decision(NUT,True,evaluate(NUT,{},[(1,0,nut(False,True))]))
    def test_unaffected_tasks(self):
        for task in (PUSH,):
            for b in (False,True):
                self.assertIs(decision(task,b,{}),b)





class OrderTests(unittest.TestCase):
    def test_horizontal_nested_and_native(self):
        seq=cups()
        for _,_,m in seq:
            for o in m['objects'].values():
                o['pose'][3:]=[math.cos(.72),0,math.sin(.72),0]
        for old in (True,False):
            self.assertFalse(decision(CUP,old,evaluate(CUP,P,seq)))

    def check(self,task,events,base=True):
        p=dict(body_arm='left',cap_arm='right',support_arm='right',manipulation_arm='left',
               initial_upper_xy=[0.,0.],minimum_travel_m=.05,require_top_book_hold=True)
        frames=[]
        for i,(travel,grip,dx) in enumerate(events):
            right=dict(fingers={'right':[.1,.1 if grip else 0.]},pose=[dx,0,.2,1,0,0,0])
            left=dict(fingers={'left':[.1,.1]})
            m=dict(objects=dict(cap=right,body=left,middle_book=left,upper_book=right),
                   criteria=dict(tip_in_cap_cavity=travel<0,current_axial_gap_m=travel,
                                 outward_travel_m=travel))
            frames.append((i,i/12,m))
        return decision(task,base,evaluate(task,p,frames))

    def test_cap_regrasp_and_retry(self):
        slipped=[(-.01,True,0),(.01,False,0),(.012,True,0)]
        self.assertFalse(self.check(CAP,slipped))
        self.assertFalse(self.check(CAP,slipped+[(.001,True,0),(.01,True,0)]))
        self.assertTrue(self.check(CAP,slipped+[(-.01,True,0),(.002,True,0)]))
        self.assertFalse(self.check(CAP,[(-.01,True,0),(.002,True,0)],False))

    def test_book_late_grip_unless_repulled(self):
        slipped=[(.03,True,.004),(.049,False,.006),(.05,True,.006)]
        self.assertFalse(self.check(BOOK,slipped))
        self.assertTrue(self.check(BOOK,slipped+[(.02,True,.003),(.048,True,.002)]))

    def test_top_displacement_at_crossing_and_end(self):
        for x,y in ((.07,.005),(.005,.07)):
            self.assertFalse(self.check(BOOK,[(.03,True,0),(.05,True,x),(.05,True,y)]))
        self.assertTrue(self.check(BOOK,[(.01,False,.08),(.04,True,.01),(.05,True,.01)]))

    def test_nut_lateral_is_diagnostic_only(self):
        m=nut(True,True)
        m['objects']['nut']['corners']=[[.20,0,.11]]
        e=evaluate(NUT,{},[(1,.1,m)])
        self.assertFalse(e['axial_observation'])
        self.assertTrue(decision(NUT,True,e))

if __name__=='__main__':
    unittest.main()
