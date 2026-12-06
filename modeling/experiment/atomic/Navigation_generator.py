import math
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel


class Navigation_generator(DEVSAtomicModel):
    def __init__(self, ID, objConfiguration, vehicleID, scenario):
        super().__init__(ID)
        self.vehicleID, self.goal, self.blocks = vehicleID, scenario['goal'], scenario['blocks']
        self.distance = objConfiguration.getConfiguration("triggerDistance")

        self.addInputPort("ManeuverState_I")
        self.addInputPort("Complete_job_I")
        self.addOutputPort("amrGoCommand")
        self.addOutputPort("MapUpdate_O")
        self.addStateVariable("state", "GOAL")

    def funcExternalTransition(self, strPort, objEvent):
        state = self.getStateValue("state")
        if strPort == "Complete_job_I":
            self.setStateValue("state", "END")
        elif state == "WATCH" and min(math.dist((objEvent.x, objEvent.y), ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2))
                                      for b in self.blocks) < self.distance:
            self.setStateValue("state", "BLOCK")
        else:
            self.continueTimeAdvance()

    def funcOutput(self):
        state = self.getStateValue("state")
        if state == "GOAL":
            self.addOutputEvent("amrGoCommand", {'amrID': self.vehicleID, 'action': 'GO',
                                                 'x': self.goal[0], 'y': self.goal[1]})
        elif state == "BLOCK":
            for block in self.blocks:
                self.addOutputEvent("MapUpdate_O", tuple(map(float, block)))

    def funcInternalTransition(self):
        state = self.getStateValue("state")
        self.setStateValue("state", "WATCH" if state == "GOAL" and len(self.blocks) else "END")

    def funcTimeAdvance(self):
        return 0 if self.getStateValue("state") in ("GOAL", "BLOCK") else float('inf')
