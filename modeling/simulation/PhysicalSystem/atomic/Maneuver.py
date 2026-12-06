import math
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel
from modeling.Message.MsgCurPose import MsgCurrentPose


class Maneuver(DEVSAtomicModel):
    def __init__(self, ID, objConfiguration, globalVar):
        super().__init__(ID)
        g = objConfiguration.getConfiguration
        self.vehicleID = ID.split('_', 1)[0]
        start = globalVar.getInitVehicleInfo()[self.vehicleID]
        x, y = start.getCoordinates()
        self.pose = (x, y, start.getYaw() or 0.0, 0.0, 0.0, 0.0)
        self.command = (0.0, 0.0)
        self.dt, self.radius = g("dt"), g("robot_radius")
        self.v_min, self.v_max, self.w_max = g("min_speed"), g("max_speed"), g("max_yaw_rate")
        self.accel, self.yaw_accel = g("max_accel"), g("max_delta_yaw_rate")

        self.addInputPort("RequestManeuver_I")
        self.addInputPort("Docking_I")
        self.addInputPort("Complete_I")
        self.addInputPort("Complete_job_I")
        self.addOutputPort("MyManeuverState_O")
        self.addStateVariable("state", "INIT")

    def advance(self, elapsed):
        x, y, yaw, v, w, odometer = self.pose
        v = min(max(v + min(max(self.command[0] - v, -self.accel * elapsed), self.accel * elapsed), self.v_min), self.v_max)
        w = min(max(w + min(max(self.command[1] - w, -self.yaw_accel * elapsed), self.yaw_accel * elapsed),
                    -self.w_max), self.w_max)
        yaw += w * elapsed
        return x + v * math.cos(yaw) * elapsed, y + v * math.sin(yaw) * elapsed, yaw, v, w, odometer + abs(v) * elapsed

    def funcExternalTransition(self, strPort, objEvent):
        state = self.getStateValue("state")
        if strPort == "Complete_job_I":
            self.setStateValue("state", "END")
        elif state == "END" or objEvent.strID.split('_', 1)[0] != self.vehicleID:
            self.continueTimeAdvance()
        else:
            if state == "MOVE":
                self.pose = self.advance(self.getTime() - self.time)
            if strPort == "RequestManeuver_I":
                self.command = (objEvent.v, objEvent.w)
                self.setStateValue("state", "MOVE")
            else:
                self.pose, self.command = self.pose[:3] + (0.0, 0.0) + self.pose[5:], (0.0, 0.0)
                self.setStateValue("state", "HALT")

    def funcInternalTransition(self):
        if self.getStateValue("state") == "MOVE":
            self.pose = self.advance(self.dt)
        else:
            self.setStateValue("state", "WAIT")

    def funcOutput(self):
        state = self.getStateValue("state")
        if state in ("INIT", "MOVE", "HALT"):
            x, y, yaw, v, w, odometer = self.advance(self.dt) if state == "MOVE" else self.pose
            self.addOutputEvent("MyManeuverState_O", MsgCurrentPose(self.vehicleID, x, y, yaw, v, w, odometer, self.radius))

    def funcTimeAdvance(self):
        state = self.getStateValue("state")
        if state == "MOVE":
            return self.dt
        if state in ("INIT", "HALT"):
            return 0
        return float('inf')
