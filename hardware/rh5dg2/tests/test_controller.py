"""Real ROS 2 and PTY regression. The only usable serial port is created here."""
import json
import os
import pty
import select
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from control import AXES, INDEX, WholeHand, bridge_frame, latest
from hand import Hand


class MappingTests(unittest.TestCase):
    def test_wrist_basis_commutes_with_physical_rotation(self):
        local = np.array([.03, -.01, .12])
        rot = Rotation.from_rotvec([.7, -.3, .2])
        p, q = bridge_frame({7: rot.apply(local)}, rot.as_quat())
        np.testing.assert_allclose(Rotation.from_quat(q).inv().apply(p[7]), [local[2], -local[0], local[1]], atol=1e-7)

    def test_targets_by_name_ignore_five_mimics(self):
        model = WholeHand.__new__(WholeHand)
        model.limits = {name:(0.,1.) for name,_,_ in AXES}
        names = ['right_index_dip_joint'] + [name for name,_,_ in reversed(AXES)]
        q = np.zeros(len(names))
        q[names.index('right_index_pitch_joint')] = 1.
        q[names.index('right_middle_mcp_joint')] = .5
        model.bridge = Mock(joint_names=names)
        model.bridge.retarget.return_value=q
        a = model.targets({0:np.zeros(3)}, np.array([0.,0.,0.,1.]))
        self.assertEqual((a[INDEX],a[5],a[3],a[2]), (900,-150,0,1650))
        self.assertEqual(len(a), 13)

    def test_expired_dds_sample_is_not_retimed(self):
        from unittest.mock import MagicMock
        sub = MagicMock()
        sub.handle.take_message.return_value = (object(), {'source_timestamp': time.time_ns()-500_000_000})
        self.assertIsNone(latest(sub, object))

    def test_sentinel_is_not_an_angle(self):
        with self.assertRaises(ValueError):
            Hand.command_group(Mock(), 5, [-1])


class WatchdogTest(unittest.TestCase):
    def test_disconnect_stops_wire_writes(self):
        import rclpy
        from manus_ros2_msgs.msg import ManusGlove, ManusErgonomics
        from rclpy.qos import qos_profile_sensor_data

        master, slave = pty.openpty()
        path = os.ttyname(slave)
        stop = threading.Event()
        writes = []
        faults = []
        regs = {1136+i: max(0, AXES[i][1]) for i in range(13)}
        def bus():
            data = bytearray()
            while not stop.is_set():
                if not select.select([master], [], [], .03)[0]:
                    continue
                data.extend(os.read(master, 1024))
                while len(data)>=4 and len(data)>=5+data[3]:
                    end=5+data[3]
                    packet=bytes(data[:end])
                    del data[:end]
                    op = packet[4]
                    addr = int.from_bytes(packet[5:7], 'little')
                    if packet[:2]!=b'\xeb\x90' or (sum(packet[2:-1])&255)!=packet[-1]:
                        faults.append('bad request')
                        return
                    if op==0x11:
                        payload=struct.pack('<h',regs.get(addr,0))
                    elif op==0x12 and addr==1084 and len(packet)==10:
                        raw=struct.unpack('<h',packet[7:9])[0]
                        writes.append((time.monotonic(),addr,raw))
                        regs[1140]=raw
                        payload=b'\x01'
                    else:
                        faults.append(f'unexpected command {op}, {addr}')
                        return
                    body=struct.pack('<BBBH',1,len(payload)+3,op,addr)+payload
                    os.write(master,b'\x90\xeb'+body+bytes([sum(body)&255]))
        server=threading.Thread(target=bus)
        server.start()
        proc=None
        rclpy.init()
        node=rclpy.create_node('g2_fixture')
        try:
            topic=f'/bench2dex_test_{os.getpid()}'
            pub=node.create_publisher(ManusGlove,topic,qos_profile_sensor_data)
            with tempfile.TemporaryFile(mode='w+') as log:
                proc=subprocess.Popen([sys.executable,str(HERE/'control.py'),'index','--move','--topic',topic,
                                       '--seconds','4','--port',path],stdout=log,stderr=subprocess.STDOUT)
                end=time.monotonic()+12
                while pub.get_subscription_count()==0 and time.monotonic()<end and proc.poll() is None:
                    time.sleep(.015)
                self.assertGreater(pub.get_subscription_count(),0)
                for i in range(45):
                    side='Left' if i<10 else 'Right'
                    pub.publish(ManusGlove(glove_id=4,side=side,ergonomics_count=1,
                        ergonomics=[ManusErgonomics(type='IndexMCPStretch',value=50.+i*.01)]))
                    time.sleep(.017)
                    if i==9:
                        self.assertFalse(writes)
                ended=time.monotonic()
                self.assertEqual(proc.wait(timeout=9),0)
                log.seek(0)
                output=[json.loads(line) for line in log if line.startswith('{')]
            self.assertFalse(faults)
            self.assertGreater(len(writes),3)
            self.assertLess(writes[-1][0]-ended,.150)
            self.assertGreater(time.monotonic()-writes[-1][0],1.)
            self.assertTrue(any('input_gap_ms' in v and v['writes']==len(writes) for v in output))
            self.assertEqual(output[-2]['other_max_delta_deg'],0.)
            print('PTY writes:',len(writes),'after 150ms without input:',sum(t>ended+.15 for t,_,_ in writes))
        finally:
            if proc and proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=3)
            node.destroy_node()
            rclpy.try_shutdown()
            stop.set()
            server.join()
            os.close(master)
            os.close(slave)


if __name__=='__main__':
    unittest.main()
