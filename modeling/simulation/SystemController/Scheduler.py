import math
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel
from modeling.simulation.SystemController.TransportCommand import TransportCommandManager


class Scheduler(DEVSAtomicModel):
    def __init__(self, strID, globalVar):
        super().__init__(strID)
        self.numJob = globalVar.objConfiguration.getConfiguration("numJob")
        self.equipment = globalVar.getEquipmentInfo()
        stages = {info.strStageID for info in self.equipment.values()}
        self.route = ["STAGE_A"] + [s for s in ("STAGE_B", "STAGE_C", "STAGE_D") if s in stages] + ["STAGE_OUT"]
        self.free = {eq: info.strType != "SOURCE" for eq, info in self.equipment.items()}
        self.waiting, self.fleet, self.pending = [], {}, set()
        self.completed, self.command = 0, None
        self.commandManager = TransportCommandManager(globalVar)
        self.state = "WAIT"

        self.addInputPort("informDone")
        self.addInputPort("informFree")
        self.addInputPort("fleetInfo")
        self.addOutputPort("taskAssign")
        self.addOutputPort("Complete_job_O")
        self.addStateVariable('strID', strID)

    def funcExternalTransition(self, strPort, objEvent):
        if self.state == "END":
            self.continueTimeAdvance()
            return
        if strPort == "informDone":
            self.waiting.append((objEvent[1], objEvent[0]))
        elif strPort == "informFree":
            self.free[objEvent] = self.equipment[objEvent].strType != "SOURCE"
            self.completed += self.equipment[objEvent].strType == "SINK"
        elif strPort == "fleetInfo":
            self.fleet = objEvent
            self.pending = {amr for amr in self.pending if objEvent[amr]['idle']}
        if self.completed == self.numJob:
            self.state = "COMPLETE"
        elif self.state == "WAIT":
            self.command = self.match()
            self.state = "COMMAND" if self.command else "WAIT"
        else:
            self.continueTimeAdvance()

    def funcOutput(self):
        if self.state == "COMMAND":
            self.addOutputEvent("taskAssign", self.command)
        elif self.state == "COMPLETE":
            self.addOutputEvent("Complete_job_O", True)

    def funcInternalTransition(self):
        if self.state == "COMMAND":
            self.command = self.match()
            self.state = "COMMAND" if self.command else "WAIT"
        else:
            self.state = "END"

    def funcTimeAdvance(self):
        return 0 if self.state in ("COMMAND", "COMPLETE") else float('inf')

    def match(self):
        for k, (job, origin) in enumerate(self.waiting):
            stage = self.route[self.route.index(self.equipment[origin].strStageID) + 1]
            target = next((eq for eq, info in self.equipment.items() if info.strStageID == stage and self.free[eq]), None)
            if target is None:
                continue
            pickup = (self.equipment[origin].outputPort or self.equipment[origin].workPosition)['position']
            idle = [(math.dist((s['x'], s['y']), (pickup['x'], pickup['y'])), amr) for amr, s in self.fleet.items()
                    if s['idle'] and amr not in self.pending]
            if not idle:
                return None
            amr = min(idle)[1]
            command = self.commandManager.createCommand(job, self.equipment[origin], self.equipment[target])
            command.assignAMR(amr, self.getTime())
            del self.waiting[k]
            self.free[target] = self.equipment[target].strType == "SINK"
            self.pending.add(amr)
            return command
        return None
