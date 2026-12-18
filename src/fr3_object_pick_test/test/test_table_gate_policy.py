import copy
import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'launch'))
from table_gate_policy import validate_gate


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
