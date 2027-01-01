import copy
import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'launch'))
from table_gate_policy import validate_gate, gate_window_ready, check_release_manifest


class ReleaseManifestTests(unittest.TestCase):
    def setUp(self):
        self.service = '/prism_queue/session_abc/task_1/continue_to_table'
        self.record = dict(service=self.service, adaptive_gate=True, above_pedestal=[0,0,.72])

    def test_matching_release(self):
        check_release_manifest(self.record, self.service)

    def test_reject_other_task_session_and_gate_types(self):
        for override in (dict(service=self.service.replace('task_1','task_2')),
                         dict(service=self.service.replace('abc','xyz')),
                         dict(service=self.service+'/approach'), dict(adaptive_gate=False),
                         dict(above_pedestal=None), dict(clearance_object='cube'), dict(right_held='cube')):
            with self.subTest(override=override), self.assertRaises(ValueError):
                check_release_manifest({**self.record, **override}, self.service)


class GateWindowTests(unittest.TestCase):
    def setUp(self):
        self.args = dict(elapsed=1.2, start_ns=1000000000, now_ns=1600000000,
                         joint_stamps=dict(left=1590000000, right=1580000000),
                         pose_stamps=dict(a=1590000000, b=1580000000), ids=['a','b'],
                         samples={arm:[(t,[0.]*7,[0.]*7) for t in (.3,.6,.9)]
                                  for arm in ('left','right')}, now=1.)

    def test_complete_evidence(self):
        self.assertTrue(gate_window_ready(**self.args))

    def test_wait_for_late_joint_feedback_then_accept(self):
        for arm in ('left','right'):
            for times in ([], [.7,.9], [.6,.7,.9], [-.9,-.5,0.]):
                with self.subTest(arm=arm,times=times):
                    samples = self.args['samples'].copy()
                    samples[arm] = [(t,[0.]*7,[0.]*7) for t in times]
                    self.assertFalse(gate_window_ready(**{**self.args,'samples':samples}))
                    samples[arm] = [(.4,[0.]*7,[0.]*7),(.7,[0.]*7,[0.]*7),(.9,[0.]*7,[0.]*7)]
                    self.assertTrue(gate_window_ready(**{**self.args,'samples':samples}))

    def test_one_incomplete_arm_does_not_hide_motion_in_other(self):
        self.args['samples']['left'] = []
        self.args['samples']['right'][-1][2][0] = .1
        with self.assertRaises(ValueError):
            gate_window_ready(**self.args)

    def test_no_early_permission(self):
        for change in [dict(elapsed=.99), dict(now_ns=1599999999), dict(start_ns=0),
                       dict(now_ns=900000000), dict(joint_stamps=dict(left=1590000000)),
                       dict(pose_stamps=dict(a=1590000000)), dict(now_ns=1900000000)]:
            with self.subTest(change=change):
                self.assertFalse(gate_window_ready(**{**self.args, **change}))

    def test_either_arm_moving_blocks_permit(self):
        for arm in ('left','right'):
            samples=copy.deepcopy(self.args['samples'])
            samples[arm][-1][2][0]=.1
            with self.assertRaises(ValueError):
                gate_window_ready(**{**self.args, 'samples':samples})


class GateTests(unittest.TestCase):
    def fixture(self):
        spec={'shape':'cuboid','dimensions_m':[.06,.04,.035]}
        manifest={'object_id':'a','table_center':[0,0,.57],'table_size':[.6,.4,.06],
                  'objects':[{'object_id':'a','center':[-.1425,-.88,.5025],'spec':spec},
                             {'object_id':'b','center':[.1425,-.88,.5025],'spec':spec}]}
        poses={'a':([-.1425,-.76,.5425],[0,0,0,1]),'b':([.1425,-.88,.5025],[0,0,0,1])}
        received={'a':1.,'b':1.};samples=[(.4,[0]*7,[0]*7),(.7,[0]*7,[0]*7),(1.,[0]*7,[0]*7)]
        return [manifest,poses,received,samples,[('a','left_fr3v2_hand_tcp')],{'b'},1.]

    def test_valid_selected_object_and_idle_obstacle(self):validate_gate(*self.fixture())

    def test_early_approach_requires_both_grasps_and_empty_table(self):
        args=self.fixture()
        args[0].update(pipeline_stop=[-.04,-.34,.8175],right_held='b',right_entry=[.14,.88,.54])
        args[1]['a']=([-.04,-.34,.8175],[0,0,0,1])
        args[1]['b']=([.14,.88,.54],[0,0,0,1])
        args[4].insert(0,('b','right_fr3v2_hand_tcp'))
        args[5]=set()
        validate_gate(*args)
        for fault in ('table','missing','wrong_hand','duplicate','stale'):
            bad=copy.deepcopy(args)
            if fault=='table':bad[1]['b'][0][1]=0
            if fault=='missing':bad[4].pop(0)
            if fault=='wrong_hand':bad[4][0]=('b','left_fr3v2_hand_tcp')
            if fault=='duplicate':bad[5].add('b')
            if fault=='stale':bad[2]['b']=-1
            with self.assertRaises(ValueError):validate_gate(*bad)

    def test_zone_lock_accepts_moving_right_arm_clear_of_table(self):
        args=self.fixture()
        args[0].update(pipeline_stop=[-.04,-.34,.8175],right_held='b',right_entry=[.14,.88,.54],independent=True)
        args[1]['a']=([-.04,-.34,.8175],[0,0,0,1])
        args[1]['b']=([.10,.50,.76],[0,0,.38,.92])        # in transit, turning, not at right_entry
        args[3]=[(.4,[0]*7,[.2]*7),(.7,[.1]*7,[.2]*7),(1.,[.2]*7,[.2]*7)]  # right arm moving
        carried=copy.deepcopy(args)
        carried[4].insert(0,('b','right_fr3v2_hand_tcp'));carried[5]=set()
        validate_gate(*carried)
        placed=copy.deepcopy(args)                          # already on its shelf
        placed[1]['b']=([.1425,.88,.5025],[0,0,0,1])
        validate_gate(*placed)
        for fault in ('on_table','wrong_hand','stale'):
            bad=copy.deepcopy(carried)
            if fault=='on_table':bad[1]['b']=([0,0,.70],[0,0,0,1])
            if fault=='wrong_hand':bad[4][0]=('b','left_fr3v2_hand_tcp')
            if fault=='stale':bad[2]['b']=-1
            with self.assertRaises(ValueError):validate_gate(*bad)
        strict=copy.deepcopy(carried);del strict[0]['independent']
        with self.assertRaises(ValueError):validate_gate(*strict)

    def test_early_release_gate_accepts_clear_right_object_only_with_zone_lock(self):
        args=self.fixture()
        above=[0,0,.7175]
        args[0].update(above_pedestal=above,right_held='b',independent=True)
        args[1]['a']=(above,[0,0,0,1])
        args[1]['b']=([.10,.50,.76],[0,0,.38,.92])
        args[3]=[(.4,[0]*7,[.2]*7),(.7,[.1]*7,[.2]*7),(1.,[.2]*7,[.2]*7)]
        carried=copy.deepcopy(args)
        carried[4].insert(0,('b','right_fr3v2_hand_tcp'));carried[5]=set()
        validate_gate(*carried)
        placed=copy.deepcopy(args)
        placed[1]['b']=([.1425,.88,.5025],[0,0,0,1])
        validate_gate(*placed)
        on_pedestal=copy.deepcopy(args)
        on_pedestal[1]['b']=([0,0,.70],[0,0,0,1])
        with self.assertRaises(ValueError):validate_gate(*on_pedestal)
        strict=copy.deepcopy(carried);del strict[0]['independent']
        with self.assertRaises(ValueError):validate_gate(*strict)

    def test_final_gate_above_pedestal_requires_released_right_object(self):
        args=self.fixture()
        args[0]['above_pedestal']=[0,0,.7175]
        args[1]['a']=([0,0,.7175],[0,0,math.sqrt(.5),math.sqrt(.5)])
        validate_gate(*args)
        args[4].append(('b','right_fr3v2_hand_tcp'))
        with self.assertRaises(ValueError):validate_gate(*args)
        args[4].pop()
        args[1]['a'][0][2]-=.02
        with self.assertRaises(ValueError):validate_gate(*args)

    def test_pipeline_requires_exact_stop_outside_shared_table(self):
        args=self.fixture()
        args[0]['pipeline_stop']=[-.04,-.34,.8175]
        with self.assertRaises(ValueError):validate_gate(*args)
        args[1]['a']=([-.04,-.34,.8175],[0,0,0,1])
        validate_gate(*args)
        for y in (-.21, float('nan')):
            args[0]['pipeline_stop'][1]=y
            with self.assertRaises(ValueError):validate_gate(*args)

    def test_wrong_missing_or_duplicate_attachment_rejected(self):
        for attachment in ([],[('b','left_fr3v2_hand_tcp')],[('a','right_fr3v2_hand_tcp')],
                           [('a','left_fr3v2_hand_tcp'),('b','right_fr3v2_hand_tcp')]):
            data=self.fixture();data[4]=attachment
            with self.assertRaises(ValueError):validate_gate(*data)

    def test_missing_idle_obstacle_and_world_duplicate_rejected(self):
        for world in (set(),{'a','b'}):
            data=self.fixture();data[5]=world
            with self.assertRaises(ValueError):validate_gate(*data)

    def test_stale_wrong_rotated_or_nonfinite_object_rejected(self):
        for key in ('a','b'):
            data=self.fixture();data[2][key]=-.1
            with self.assertRaises(ValueError):validate_gate(*data)
            data=self.fixture();data[1][key][0][0]+=.01
            with self.assertRaises(ValueError):validate_gate(*data)
            data=self.fixture();data[1][key]= (data[1][key][0],[math.sin(.02),0,0,math.cos(.02)])
            with self.assertRaises(ValueError):validate_gate(*data)
            data=self.fixture();data[1][key][0][1]=float('nan')
            with self.assertRaises(ValueError):validate_gate(*data)

    def test_shared_table_occupancy_rejected_even_at_expected_cell(self):
        data=self.fixture();data[0]['objects'][1]['center']=[0,0,.5025];data[1]['b'][0][:]=[0,0,.5025]
        with self.assertRaisesRegex(ValueError,'Shared table'):validate_gate(*data)

    def test_clearance_check_does_not_grant_table_continuation(self):
        data = self.fixture()
        data[0]['objects'][1]['center'] = [0, 0, .5025]
        data[1]['b'][0][:] = [0, 0, .5025]
        validate_gate(*data, expected_table_object='b')
        with self.assertRaisesRegex(ValueError, 'Shared table'):
            validate_gate(*data)
        data[0]['objects'][1]['center'][1] = .88
        with self.assertRaisesRegex(ValueError, 'waiting/resting location'):
            validate_gate(*data)
        data[1]['b'][0][1] = .88
        validate_gate(*data)

    def test_right_motion_stale_and_incomplete_samples_rejected(self):
        for change in ('velocity','position','stale','few','short','incomplete'):
            data=self.fixture()
            if change=='velocity':data[3][1][2][0]=.02
            if change=='position':data[3][0][1][0]=.005
            if change=='stale':data[6]=2.1;data[2]={'a':2.1,'b':2.1}
            if change=='few':data[3]=data[3][-1:]
            if change=='short':data[3]=[(.9,[0]*7,[0]*7),(.95,[0]*7,[0]*7),(1.,[0]*7,[0]*7)]
            if change=='incomplete':data[3][0][2].pop()
            with self.assertRaises(ValueError):validate_gate(*data)

    def test_placed_prism_is_kept_at_target_for_next_task(self):
        data=self.fixture();data[0]['objects'][1]['center'][1]=.88;data[1]['b'][0][1]=.88
        validate_gate(*data)


if __name__=='__main__':unittest.main()
