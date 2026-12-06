import math
import time
import numpy as np
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel
from modeling.Message.MsgManeuverState import MsgManeuverState
from modeling.Message.MsgCommand import MsgCommand
from Algorithm.PathPlanning.Local_path.DWA import DWAPlanner
from Algorithm.PathPlanning.Local_path.MPC import MPCPlanner
from Algorithm.PathPlanning.Local_path.SAC import SACPlanner
from Algorithm.PathPlanning.Local_path.common import perceive, speed_cap

LOCAL_PLANNERS = {"DWA": DWAPlanner, "MPC": MPCPlanner, "SAC": SACPlanner}


def boxes(obstacleInfo):
    rects, nodes = [], []
    for obs in obstacleInfo:
        p, b = obs['position'], obs['boundingBox']
        rects.append((p['x'] - b['width'] / 2, p['y'] - b['height'] / 2, p['x'] + b['width'] / 2, p['y'] + b['height'] / 2))
        nodes.append(obs.get('nodeID'))
    return np.array(rects, float).reshape(-1, 4), nodes


class LocalPlanner(DEVSAtomicModel):
    def __init__(self, ID, objConfiguration, globalVar, algorithm):
        super().__init__(ID)
        g = objConfiguration.getConfiguration
        self.globalVar = globalVar
        self.vehicleID = ID.split('_', 1)[0]
        self.planner = LOCAL_PLANNERS[algorithm](objConfiguration)
        self.period, self.tolerance, self.radius = g("dt"), g("target_tolerance"), g("robot_radius")
        self.perception = (g("sensing_range"), math.radians(g("field_of_view")), g("critical_distance"),
                           g("warning_distance"), g("predict_time"))
        self.v_max, self.w_max, self.accel, self.dock_time = g("max_speed"), g("max_yaw_rate"), g("max_accel"), g("docking_time")
        self.stall_time, self.stall_progress, self.stall_motion = \
            g("replan_check_time"), g("replan_check_progress"), g("replan_check_movement")
        self.rects, self.nodes = boxes(globalVar.getObstacleInfo())
        self.pose = list(globalVar.getInitVehicleInfo()[self.vehicleID].getCoordinates()) + [0.0, 0.0, 0.0]
        self.others = {}
        self.path, self.index, self.phase, self.node, self.job = [], 0, None, None, None
        self.command, self.anchor = (0.0, 0.0), None

        self.addInputPort("GlobalWaypoint_I")
        self.addInputPort("ManeuverState_I")
        self.addInputPort("OtherManeuverState_I")
        self.addInputPort("UndockingComplete_I")
        self.addInputPort("MapUpdate_I")
        self.addInputPort("Complete_job_I")
        self.addOutputPort("RequestManeuver_O")
        self.addOutputPort("Replan")
        self.addOutputPort("Docking_O")
        self.addOutputPort("EquipmentDocking")
        self.addOutputPort("UndockingComplete_O")
        self.addOutputPort("Complete_O")
        self.addStateVariable("state", "WAIT")

    def funcExternalTransition(self, strPort, objEvent):
        state = self.getStateValue("state")
        if strPort == "Complete_job_I":
            self.setStateValue("state", "END")
        elif state == "END":
            self.continueTimeAdvance()
        elif strPort == "GlobalWaypoint_I" and objEvent.strID.split('_', 1)[0] == self.vehicleID:
            self.path, self.index, self.anchor = list(objEvent.path), 0, None
            self.phase, self.node, self.job = objEvent.transportPhase, objEvent.goalNodeID, objEvent.jobID
            self.setStateValue("state", "PLAN")
        elif strPort == "UndockingComplete_I" and objEvent[0] == self.vehicleID and state == "WAIT":
            self.setStateValue("state", "UNDOCKING")
        else:
            if strPort == "ManeuverState_I" and objEvent.strID == self.vehicleID:
                self.pose = [objEvent.x, objEvent.y, objEvent.yaw, objEvent.lin_vel, objEvent.ang_vel]
            elif strPort == "OtherManeuverState_I":
                self.others[objEvent.strID] = objEvent
            elif strPort == "MapUpdate_I":
                self.rects = np.vstack([self.rects, np.array(objEvent, float)[None]])
                self.nodes.append(None)
            self.continueTimeAdvance()

    def funcInternalTransition(self):
        state = self.getStateValue("state")
        if state == "PLAN":
            if self.stalled():
                self.setStateValue("state", "REPLAN")
                return
            while math.dist(self.pose[:2], self.path[self.index]) < (self.radius if self.index < len(self.path) - 1 else self.tolerance):
                if self.index == len(self.path) - 1:
                    self.setStateValue("state", "ARRIVE" if self.phase is None else "DOCKING")
                    return
                self.index, self.anchor = self.index + 1, None
            start = time.perf_counter()
            self.command = self.planner.plan(self.pose[:3] + list(self.command), self.path[self.index],
                                             self.perceived(), self.static(),
                                             speed_cap(self.pose, self.path[self.index:], self.v_max, self.w_max,
                                                       self.accel, self.tolerance, self.period))
            self.globalVar.LocalPlanner_algorithm_time += time.perf_counter() - start
            self.globalVar.LocalPlanner_call_count += 1
            self.setStateValue("state", "SEND")
        elif state == "SEND":
            self.setStateValue("state", "PLAN")
        elif state == "DOCKING" and self.phase == "WAITING":
            self.setStateValue("state", "UNDOCKING")
        else:
            self.setStateValue("state", "WAIT")

    def funcOutput(self):
        state = self.getStateValue("state")
        if state == "SEND":
            self.addOutputEvent("RequestManeuver_O", MsgCommand(self.ID, *self.command))
        elif state in ("REPLAN", "ARRIVE"):
            self.addOutputEvent("Replan" if state == "REPLAN" else "Complete_O",
                                MsgManeuverState(self.ID, self.pose[0], self.pose[1]))
        elif state == "DOCKING":
            self.addOutputEvent("Docking_O", MsgManeuverState(self.ID, self.pose[0], self.pose[1]))
            if self.phase != "WAITING":
                self.addOutputEvent("EquipmentDocking", [self.vehicleID, self.node.split('_')[0], self.phase, self.job])
        elif state == "UNDOCKING":
            location = self.node if self.phase == "WAITING" else self.node.split('_')[0]
            self.addOutputEvent("UndockingComplete_O", [self.vehicleID, location, self.job, self.phase])

    def funcTimeAdvance(self):
        state = self.getStateValue("state")
        if state == "PLAN":
            return self.period
        if state == "UNDOCKING":
            return self.dock_time
        if state in ("SEND", "REPLAN", "ARRIVE", "DOCKING"):
            return 0
        return float('inf')

    def stalled(self):
        now, position = self.getTime(), self.pose[:2]
        distance = math.dist(position, self.path[self.index])
        if self.anchor is None:
            self.anchor = (now, position, distance)
            return False
        if now - self.anchor[0] < self.stall_time:
            return False
        stalled = self.anchor[2] - distance < self.stall_progress or math.dist(position, self.anchor[1]) < self.stall_motion
        self.anchor = None
        return stalled

    def perceived(self):
        return perceive(self.pose, [(o.x, o.y, o.lin_vel * math.cos(o.yaw), o.lin_vel * math.sin(o.yaw), o.radius)
                                    for o in self.others.values()], *self.perception)

    def static(self):
        excluded = {self.node} - {None}
        x, y = self.pose[0], self.pose[1]
        gx, gy = self.path[-1]
        keep = [k for k, (r, n) in enumerate(zip(self.rects, self.nodes)) if n not in excluded
                and not (r[0] <= x <= r[2] and r[1] <= y <= r[3]) and not (r[0] <= gx <= r[2] and r[1] <= gy <= r[3])]
        return self.rects[keep]
