from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel


class Sensor(DEVSAtomicModel):
    def __init__(self, ID, objConfiguration):
        super().__init__(ID)
        self.vehicleID = ID.split('_', 1)[0]
        self.period = objConfiguration.getConfiguration("dt")
        self.poses = {}

        self.addInputPort("OtherManeuverState_I")
        self.addInputPort("Complete_job_I")
        self.addOutputPort("OtherManeuverState_O")
        self.addStateVariable("state", "INIT")

    def funcExternalTransition(self, strPort, objEvent):
        state = self.getStateValue("state")
        if strPort == "Complete_job_I":
            self.setStateValue("state", "WAIT")
        elif state != "WAIT" and objEvent.strID != self.vehicleID:
            self.poses[objEvent.strID] = objEvent
            if state == "INIT":
                self.setStateValue("state", "ACTIVE")
            else:
                self.continueTimeAdvance()
        else:
            self.continueTimeAdvance()

    def funcOutput(self):
        if self.getStateValue("state") == "ACTIVE":
            for pose in self.poses.values():
                self.addOutputEvent("OtherManeuverState_O", pose)

    def funcInternalTransition(self):
        pass

    def funcTimeAdvance(self):
        return self.period if self.getStateValue("state") == "ACTIVE" else float('inf')
