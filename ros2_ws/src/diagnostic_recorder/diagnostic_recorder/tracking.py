"""Bounded controller feedback, matched by stage ROS time and joint name."""
from collections import deque


def stamp_ns(header):
    stamp = header['stamp']
    return stamp['sec'] * 10**9 + stamp['nanosec']


class Tracking:
    def __init__(self):
        self.samples = deque(maxlen=16000)

    def observe(self, msg):
        stamp = msg.header.stamp
        actual = getattr(msg, 'feedback', None) or msg.actual
        ref = getattr(msg, 'reference', None) or msg.desired
        row = {}
        for i, name in enumerate(msg.joint_names):
            error = speed = None
            if i < len(msg.error.positions):
                error = abs(msg.error.positions[i])
            elif i < min(len(ref.positions), len(actual.positions)):
                error = abs(ref.positions[i] - actual.positions[i])
            if i < len(actual.velocities):
                speed = abs(actual.velocities[i])
            position = actual.positions[i] if i < len(actual.positions) else None
            row[name] = error, speed, position
        self.samples.append((stamp.sec * 10**9 + stamp.nanosec, row))

    def match(self, stage):
        start = stamp_ns(stage['header'])
        end = start + round(stage['elapsed_seconds'] * 1e9)
        joints = {name: dict(samples=0, start_error=None, end_error=None,
                             peak_error=None, peak_error_s=None, peak_velocity=None,
                             position_delta_peak_per_s=None)
                  for segment in stage['segments'] for name in segment['joint_names']}
        previous = {}
        for stamp, row in self.samples:
            if not start <= stamp <= end:
                continue
            for name in joints.keys() & row.keys():
                stat = joints[name]
                error, speed, position = row[name]
                # The serial interface may publish a constant zero velocity.
                # Keep the position difference estimate separate from reported speed.
                if position is not None:
                    if name in previous:
                        last, value = previous[name]
                        if stamp > last:
                            estimate = abs(position-value)*1e9/(stamp-last)
                            stat['position_delta_peak_per_s'] = max(
                                stat['position_delta_peak_per_s'] or 0., estimate)
                    previous[name] = stamp, position
                stat['samples'] += 1
                if speed is not None:
                    stat['peak_velocity'] = max(stat['peak_velocity'] or 0., speed)
                if error is not None:
                    if stat['start_error'] is None:
                        stat['start_error'] = error
                    stat['end_error'] = error
                    if stat['peak_error'] is None or stat['peak_error'] < error:
                        stat.update(peak_error=error, peak_error_s=(stamp-start)/1e9)
        return joints
