"""Simulation-only CARLA/ROS time alignment. Never set /clock or ego pose."""
import math
from collections import deque
from statistics import median

class FusionClock:
    def __init__(self):
        self.history=deque(maxlen=256)
        self.offsets=deque(maxlen=80)
        self.offset=None
        self.last_ros=None
        self.last_wall=None
        self.last_sim=None

    def observe(self, snapshot, ros, clock_wall, wall, stationary, coordinate_ok):
        sim=snapshot.timestamp.elapsed_seconds
        if not all(math.isfinite(x) for x in (sim,ros,clock_wall,wall)) or not 0<=wall-clock_wall<=.75:
            raise RuntimeError('CARLA/ROS clock mismatch (clock stale or invalid)')
        if (self.last_sim is not None and sim<self.last_sim-1e-6) or (self.last_ros is not None and ros<self.last_ros-1e-6):
            raise RuntimeError('CARLA/ROS clock mismatch (clock reset; restart required)')
        if self.last_sim is None or sim>self.last_sim:
            self.history.append((sim,snapshot));self.last_sim=sim
        while len(self.history)>2 and self.history[1][0]<sim-8:self.history.popleft()
        advanced=self.last_ros is None or ros>self.last_ros
        if advanced:
            self.last_ros=ros;self.last_wall=wall
        if self.last_wall is None or wall-self.last_wall>1.5:
            raise RuntimeError('CARLA/ROS clock mismatch (clock not advancing)')
        delta=sim-ros
        if self.offset is None:
            if not stationary or not coordinate_ok:
                self.offsets.clear();return False
            if advanced and wall-clock_wall<=.35:
                self.offsets.append((wall,delta))
            while self.offsets and wall-self.offsets[0][0]>10:self.offsets.popleft()
            vals=[v for _,v in self.offsets]
            if len(vals)>=8 and self.offsets[-1][0]-self.offsets[0][0]>=2 and max(vals)-min(vals)<=.6:
                self.offset=median(vals)
            else:return False
        if abs(delta-self.offset)>.8:
            raise RuntimeError(f'CARLA/ROS clock mismatch (offset drift {delta-self.offset:.3f}s)')
        return True

    def at(self, ros_stamp):
        if self.offset is None or not math.isfinite(ros_stamp) or not self.history:
            raise RuntimeError('CARLA/ROS clock mismatch (no calibrated history)')
        target=ros_stamp+self.offset
        t,snap=min(self.history,key=lambda item:abs(item[0]-target))
        if abs(t-target)>.25:
            raise RuntimeError(f'CARLA/ROS clock mismatch (snapshot gap {abs(t-target):.3f}s)')
        return snap
