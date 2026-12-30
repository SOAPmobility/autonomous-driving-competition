"""ROS/Arduino 미연결 상태의 통합 핵심 시험. 프로젝트 루트에서 실행."""
import math
import sys
import unittest
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root/'src/cle53_driving'), str(root/'src/cle53_parking')]
from cle53_driving.core.protocol import US_NAMES, decode_state, encode_stop
from cle53_driving.core.interlock import forward_clearance, motion_reason
from cle53_driving.core.control import LaneTarget, PurePursuit
from cle53_driving.core.avoid import Avoider, Obstacles, LINE_DASHED, LINE_SOLID, BLOCKED
from cle53_parking.core.parking_fsm import ParkingFSM
from cle53_parking.core.simulator import ParkingSim, SimConfig, run_fsm
import numpy as np


class IntegrationTest(unittest.TestCase):
    def setUp(self):
        self.state = decode_state('S,247,250,38,48,23,83,49,51,17')
        self.ranges = [3.0]*360

    def test_user_sensor_layout(self):
        self.assertEqual(US_NAMES, ['rear_diag_left','rear_diag_right','left','right','rear_left','rear_right'])
        st = decode_state('S,247,512,38,48,23,83,49,51,1')
        self.assertEqual(st.us_cm,[38,48,23,83,49,51])
        self.assertTrue(st.watchdog)
        self.assertFalse(st.stop_supported)
        self.assertEqual(encode_stop(), 'X\n')

    def test_protocol_bad_frames(self):
        for bad in ['S,1,2', 'S,1024,512,1,2,3,4,5,6,16', 'S,247,250,1,2,3,4,5,6,foo']:
            self.assertIsNone(decode_state(bad))

    def scan(self, offset=0):
        return forward_clearance(self.ranges, -math.pi, math.pi/180, .05, 8, offset)

    def test_lidar_forward(self):
        self.assertEqual(self.scan(), 3)
        self.ranges[180] = .42
        self.assertEqual(self.scan(), .42)
        self.assertEqual(self.scan(180), 3)

    def test_lidar_invalid(self):
        self.ranges = [math.nan]*360
        self.assertIsNone(self.scan())
        self.ranges = [math.inf]*360
        self.assertIsNone(self.scan())

    def test_lidar_close_and_missing(self):
        self.assertEqual(motion_reason([0,70,70], self.state,.1,.4,.1),'FRONT_OBSTACLE')
        self.assertEqual(motion_reason([0,70,70], self.state,.1,3,2),'LIDAR_LOST_OR_INVALID')
        self.assertEqual(motion_reason([0,70,70], self.state,.1,None,.1),'LIDAR_LOST_OR_INVALID')
        self.assertEqual(motion_reason([0,70,70], self.state,.1,3,.1),'')

    def test_serial_and_calibration_invalid(self):
        self.assertEqual(motion_reason([0,70,70],self.state,1,3,0),'ARDUINO_STATE_LOST')
        old = decode_state('S,247,512,38,48,23,83,49,51,1')
        self.assertEqual(motion_reason([0,70,70],old,.1,3,.1),'FIRMWARE_UPDATE_REQUIRED')
        fault = decode_state('S,247,250,38,48,23,83,49,51,20')
        self.assertEqual(motion_reason([0,70,70],fault,.1,3,.1),'STEERING_FAULT_OR_UNCALIBRATED')

    def test_rear_and_diagonal(self):
        self.assertEqual(motion_reason([0,-70,-70],self.state,.1,None,2),'')
        for i in (0,1,4,5):
            old=self.state.us_cm[i]
            self.state.us_cm[i]=20
            self.assertEqual(motion_reason([0,-70,-70],self.state,.1,3,.1),'REAR_OBSTACLE')
            self.state.us_cm[i]=-1
            self.assertEqual(motion_reason([0,-70,-70],self.state,.1,3,.1),'REAR_RANGE_UNKNOWN')
            self.state.us_cm[i]=old

    def test_side_and_differential(self):
        self.state.us_cm[2]=10
        self.assertEqual(motion_reason([0,70,70],self.state,.1,3,.1),'SIDE_OBSTACLE')
        self.assertEqual(motion_reason([0,70,-70],self.state,.1,3,.1),'MOTOR_COMMAND_MISMATCH')

    def test_pure_pursuit_and_avoidance(self):
        lane=LaneTarget(ok=True,confidence=1,center_poly=np.array([0.,0.,.2]),y_lo=.4,y_hi=2.5)
        self.assertGreater(PurePursuit().update(lane,.05)[0],0)
        a=Avoider()
        self.assertEqual(a.choose(Obstacles(1.,False,False),(LINE_SOLID,LINE_DASHED)),1)
        self.assertEqual(a.choose(Obstacles(1.,False,True),(LINE_DASHED,LINE_DASHED)),-1)
        a.update(lane,Obstacles(1.,False,False),LINE_SOLID,LINE_SOLID)
        self.assertEqual(a.state,BLOCKED)

    def test_parking_simulation(self):
        for slot in (0,1):
            for gap in (.25,.4,.55):
                with self.subTest(slot=slot,gap=gap):
                    result=run_fsm(ParkingSim(SimConfig(first_car_slot=slot,side_gap=gap)),ParkingFSM())
                    self.assertTrue(result['ok'], (result['why'],result['state']))


if __name__=='__main__':
    unittest.main(verbosity=2)
