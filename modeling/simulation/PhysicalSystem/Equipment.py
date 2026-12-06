from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel


class Equipment(DEVSAtomicModel):
    def __init__(self, strID, globalVar, equipmentInfo, rng):
        super().__init__(strID)
        config = globalVar.objConfiguration
        self.globalVar = globalVar
        self.info = equipmentInfo
        self.rng = rng
        self.spread = config.getConfiguration("processTimeSpread")
        self.dock_time = config.getConfiguration("docking_time")
        self.job, self.amr, self.phase, self.duration, self.requests = None, None, None, 0.0, []
        self.state = "EMPTY"

        self.addInputPort("job")
        self.addInputPort("EquipmentDocking")
        self.addOutputPort("informDone")
        self.addOutputPort("informFree")
        self.addOutputPort("UndockingComplete")
        self.addStateVariable("strID", strID)

    def stamp(self, event):
        self.globalVar.getTargetJobsByID(self.job).setTime(event, self.info.strEquipmentID, self.getTime())

    def process(self):
        mean = self.info.dblProcessTime
        self.duration = self.rng.uniform((1 - self.spread) * mean, (1 + self.spread) * mean) if mean > 0 else 0.0
        self.state = "BUSY"

    def dock(self):
        self.amr, _, self.phase, job = self.requests.pop(0)
        if self.phase == "TO_DESTINATION":
            self.job = job
        self.state = "DOCKING"

    def funcExternalTransition(self, strPort, objEvent):
        if strPort == "job" and objEvent[0] == self.ID and self.state == "EMPTY":
            self.job = objEvent[1]
            self.stamp("start")
            self.process()
        elif strPort == "EquipmentDocking" and objEvent[1] == self.ID:
            self.requests.append(objEvent)
            if self.state in ("EMPTY", "DONE"):
                self.dock()
            else:
                self.continueTimeAdvance()
        else:
            self.continueTimeAdvance()

    def funcOutput(self):
        if self.state == "BUSY":
            if self.info.strType == "SINK":
                self.addOutputEvent("informFree", self.ID)
            else:
                self.addOutputEvent("informDone", [self.ID, self.job])
        elif self.state == "UNDOCKING":
            self.addOutputEvent("UndockingComplete", [self.amr, self.ID, self.job, self.phase])
            if self.phase == "TO_FROM":
                self.addOutputEvent("informFree", self.ID)

    def funcInternalTransition(self):
        if self.state == "DOCKING":
            self.state = "UNLOAD" if self.phase == "TO_FROM" else "LOAD"
        elif self.state == "LOAD":
            self.stamp("start")
            self.state = "UNDOCKING"
        elif self.state == "UNLOAD":
            self.stamp("out")
            self.state = "UNDOCKING"
        elif self.state == "UNDOCKING":
            if self.phase == "TO_FROM":
                self.job, self.state = None, "EMPTY"
            else:
                self.process()
            self.amr, self.phase = None, None
        elif self.state == "BUSY":
            self.stamp("done")
            if self.info.strType == "SINK":
                self.stamp("out")
                self.job, self.state = None, "EMPTY"
            else:
                self.state = "DONE"
        if self.state in ("EMPTY", "DONE") and self.requests:
            self.dock()

    def funcTimeAdvance(self):
        if self.state in ("DOCKING", "UNDOCKING"):
            return self.dock_time
        if self.state in ("LOAD", "UNLOAD"):
            return self.info.dblExchangeTime
        if self.state == "BUSY":
            return self.duration
        return float('inf')
