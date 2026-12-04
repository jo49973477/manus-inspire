"""ROS 2 Humble controller for a single MANUS right glove and RH5DG2."""
import argparse
import json
import math
import os
from pathlib import Path
import time
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

from hand import ACTUAL, AXES, INDEX, Hand, bound

MAX_AGE = .15
PERIOD = .05
RATE = 30.0  # maximum commanded mechanical degrees per second
CHAINS = ("Thumb", "Index", "Middle", "Ring", "Pinky")


def emit(**data):
    print(json.dumps(dict(t=round(time.monotonic(), 3), **data)), flush=True)


def skeleton(msg):
    if msg.raw_node_count != 25 or len(msg.raw_nodes) != 25:
        raise ValueError("expected 25 raw skeleton nodes")
    nodes = {node.node_id: node for node in msg.raw_nodes}
    if nodes.keys() != set(range(25)) or nodes[0].chain_type != "Hand":
        raise ValueError("invalid wrist or node ids")
    offset = 1
    for chain in CHAINS:
        joints = ["MCP", "PIP", "DIP", "TIP"] if chain == "Thumb" else ["MCP", "PIP", "IP", "DIP", "TIP"]
        for k, joint in enumerate(joints):
            n = nodes[offset+k]
            if (n.chain_type, n.joint_type, n.parent_node_id) != (chain, joint, offset+k-1 if k else 0):
                raise ValueError(f"invalid {chain} chain at node {n.node_id}")
        offset += len(joints)
    positions = {}
    for i, n in nodes.items():
        p = n.pose.position
        positions[i] = np.array([p.x, p.y, p.z], dtype=np.float32)
    q = nodes[0].pose.orientation
    quat = np.array([q.x, q.y, q.z, q.w], dtype=np.float32)
    if not np.isfinite(list(positions.values())).all() or not .98 <= np.linalg.norm(quat) <= 1.02:
        raise ValueError("invalid skeleton position or wrist quaternion")
    return positions, quat / np.linalg.norm(quat)


def index_flex(msg):
    vals = [v.value for v in msg.ergonomics if v.type == "IndexMCPStretch"]
    if len(vals) != 1 or not math.isfinite(vals[0]):
        raise ValueError("missing/invalid IndexMCPStretch")
    return vals[0]


def index_target(flex, opened, closed):
    fraction = max(0., min(1., (flex - opened) / (closed - opened)))
    return [round(1650 - 750 * fraction)]


# Row-vector basis converting the installed publisher's pose into the
# RetargetBridge input convention for the right RH5DG2 YAML. After the
# bridge's wrist/MANO rotations: finger +Z -> model +Z, index side -X
# -> model +Y, palmar flexion -Y -> model +X (checked against URDF FK).
ROS_TO_BRIDGE = np.array([[0, -1, 0], [0, 0, 1], [1, 0, 0]], dtype=np.float32)


def bridge_frame(positions, wrist):
    basis = ROS_TO_BRIDGE
    rotation = basis.T @ Rotation.from_quat(wrist).as_matrix() @ basis
    return {i: p @ basis for i, p in positions.items()}, Rotation.from_matrix(rotation).as_quat()


class WholeHand:
    def __init__(self, root):
        from retarget_bridge import RetargetBridge
        self.bridge = RetargetBridge("rh5dg2", hand_side="right", urdf_dir=str(root))
        tree = ElementTree.parse(root / 'ur5+RH5DG2/urdf/Right_Hand.urdf')
        self.limits = {}
        for name, _, _ in AXES:
            limit = tree.find(f"./joint[@name='{name}']/limit")
            self.limits[name] = (float(limit.get("lower")), float(limit.get("upper")))
            if self.bridge.joint_names.count(name) != 1:
                raise ValueError(f"ambiguous or absent {name}")

    def targets(self, positions, wrist):
        positions, wrist = bridge_frame(positions, wrist)
        q = self.bridge.retarget(positions, wrist_quat=wrist)
        if q is None or len(q) != len(self.bridge.joint_names) or not np.isfinite(q).all():
            raise ValueError("invalid RetargetBridge result")
        angles = dict(zip(self.bridge.joint_names, q))
        result = []
        for i, (name, start, end) in enumerate(AXES):
            lo, hi = self.limits[name]
            frac = (angles[name] - lo) / (hi - lo)
            raw = bound(i, start + frac * (end - start))
            result.append(0 if raw == -1 else raw)  # -1 is the firmware no-action sentinel
        return result


def latest(sub, cls):
    # Humble's public Python callback discards rmw_message_info, and the vendor
    # message has no Header. Take directly to retain the DDS publication time.
    with sub.handle:
        pair = sub.handle.take_message(cls, False)
    if not pair or pair[0] is None:
        return None
    msg, info = pair
    stamp = info['source_timestamp']
    age = (time.time_ns()-stamp)*1e-9
    if not 0 <= age < MAX_AGE:
        return None
    return msg, stamp, time.monotonic() + MAX_AGE - age


def slew(last, desired, dt, channels):
    step = max(1, int(10 * RATE * min(dt, PERIOD)))
    out = []
    for prev, goal, i in zip(last, desired, channels):
        value = int(np.clip(goal, prev-step, prev+step))
        # Feedback can slightly overshoot its specified endpoint. Refuse a
        # large jump back into range; allow normal endpoint quantization.
        value = bound(i, value)
        if abs(value-prev) > max(step, 20):
            raise ValueError(f"channel {i} too far outside operating range: {prev}")
        out.append(0 if value == -1 else value)
    return out


class Range:
    def __init__(self):
        self.low, self.high = math.inf, -math.inf

    def add(self, value):
        self.low = min(self.low, value)
        self.high = max(self.high, value)

    def values(self):
        return [round(self.low, 2), round(self.high, 2)] if self.low <= self.high else None


def control(args):
    import rclpy
    from manus_ros2_msgs.msg import ManusGlove
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "teleop"))
    whole = WholeHand(Path(os.environ["URDF_ZOO_DIR"])) if args.mode == "all" else None
    channels = list(range(13)) if whole else [INDEX]
    rclpy.init()
    node = rclpy.create_node("bench2dex_rh5dg2")
    sub = node.create_subscription(ManusGlove, args.topic, lambda _: None,
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
    hand = None
    writes = frames = targets = 0
    previous_stamp = 0
    previous_key = None
    previous_key_time = 0.
    last_log = last_send = 0.
    started = time.monotonic()
    last_valid = started
    gap_reported = False
    input_range, wanted_range, actual_range = Range(), Range(), Range()
    baseline = None
    try:
        hand = Hand(args.port) if args.move else None
        baseline = hand.angles() if hand else None
        last = [baseline[i] for i in channels] if hand else None
        emit(mode=args.mode, topic=args.topic, motion=bool(hand), before_deg=[a/10 for a in baseline] if hand else None)
        while rclpy.ok() and (not args.seconds or time.monotonic()-started < args.seconds):
            tick = time.monotonic()
            if tick-last_valid > MAX_AGE and not gap_reported:
                emit(input_gap_ms=round((tick-last_valid)*1000), writes=writes)
                gap_reported = True
            pair = latest(sub, ManusGlove)
            if pair is None:
                time.sleep(.004)
                continue
            msg, stamp, deadline = pair
            if msg.side.lower() != "right" or stamp <= previous_stamp:
                time.sleep(.002)
                continue
            previous_stamp = stamp
            frames += 1
            try:
                if whole:
                    pos, wrist = skeleton(msg)
                    key = (np.stack(list(pos.values())).tobytes(), wrist.tobytes())
                else:
                    flex = index_flex(msg)
                    key = flex
            except ValueError as error:
                if tick-last_log >= 1:
                    emit(rejected=str(error))
                    last_log=tick
                continue
            # Some SDK versions retransmit cached poses on a wall timer.
            if key != previous_key:
                previous_key, previous_key_time = key, tick
            if tick-previous_key_time >= MAX_AGE:
                time.sleep(.004)
                continue
            last_valid, gap_reported = tick, False
            desired = whole.targets(pos, wrist) if whole else index_target(flex, args.index_open, args.index_closed)
            targets += 1
            now = time.monotonic()
            if now >= min(deadline, previous_key_time+MAX_AGE):
                continue
            gesture = None
            if whole:
                gesture = {v.type: round(v.value, 1) for v in msg.ergonomics if v.type in ("IndexMCPStretch", "IndexSpread", "MiddleSpread", "MiddleMCPStretch", "RingMCPStretch", "PinkyMCPStretch") and math.isfinite(v.value)}
                gesture["pinch_mm"] = round(float(np.linalg.norm(pos[4]-pos[9]))*1000, 1)
                gesture["index_middle_mm"] = round(float(np.linalg.norm(pos[9]-pos[14]))*1000, 1)
            sent = None
            feed = None
            if hand:
                sample = slew(last, desired, now-last_send, channels)
                if sample != last:
                    ack = hand.command_group(channels[0], sample)
                    if whole and writes == 0:
                        readback = [hand.read(1080+i) for i in channels]
                        emit(initial_block_ack=ack, sent_raw=sample, target_readback_raw=readback)
                        if readback != sample:
                            raise IOError("13-axis target readback differs; stop before sending more commands")
                    last = sent = sample
                    writes += 1
                j = channels[(targets-1) % len(channels)]
                actual = hand.read(ACTUAL+j)/10
                feed = {AXES[j][0]: actual}
                if j == INDEX:
                    actual_range.add(actual)
            last_send = now
            if not whole:
                input_range.add(flex)
                wanted_range.add(desired[0]/10)
            emit(frame=frames, glove=gesture, input_deg=None if whole else round(flex,2), desired_deg=[a/10 for a in desired],
                 sent_deg=[a/10 for a in sent] if sent else None, measured_deg=feed,
                 age_ms=round((time.time_ns()-stamp)/1e6,1), writes=writes)
            time.sleep(max(0., PERIOD-(time.monotonic()-tick)))
    finally:
        try:
            if hand and baseline is not None:
                after = hand.angles()
                emit(after_deg=[v/10 for v in after],
                     other_max_delta_deg=None if whole else max(abs(after[i]-baseline[i]) for i in range(13) if i!=INDEX)/10)
        finally:
            if hand:
                hand.close()
            node.destroy_node()
            rclpy.try_shutdown()
        emit(frames=frames, computed=targets, writes=writes, input_range_deg=input_range.values(),
             index_goal_range_deg=wanted_range.values(), index_actual_range_deg=actual_range.values())
    return 0 if targets else 2


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["index", "all"])
    p.add_argument("--topic", default="/manus_glove_0")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--seconds", type=float, default=0)
    p.add_argument("--index-open", type=float, default=0)
    p.add_argument("--index-closed", type=float, default=75)
    p.add_argument("--move", action="store_true")
    args=p.parse_args()
    if not all(map(math.isfinite,(args.seconds,args.index_open,args.index_closed))) or args.seconds < 0 or args.index_open == args.index_closed:
        p.error("invalid duration or index calibration")
    try:
        raise SystemExit(control(args))
    except KeyboardInterrupt:
        pass
