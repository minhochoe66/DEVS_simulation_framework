from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel


class Data_generator(DEVSAtomicModel):

    def __init__(self, ID, globalVar):
        super().__init__(ID)
        self.source = next(eq for eq, info in globalVar.getEquipmentInfo().items() if info.strType == "SOURCE")
        self.jobRemains = len(globalVar.getTargetJobs())
        self.jobID = 0

        self.addInputPort("sourceFree")
        self.addOutputPort("job")
        self.addStateVariable('state', 'GEN')

    def funcExternalTransition(self, strPort, event):
        if strPort == "sourceFree" and event == self.source and self.jobRemains > 0:
            self.setStateValue('state', 'GEN')
        else:
            self.continueTimeAdvance()

    def funcOutput(self):
        if self.getStateValue('state') == 'GEN':
            self.addOutputEvent("job", [self.source, self.jobID + 1])

    def funcInternalTransition(self):
        self.jobID += 1
        self.jobRemains -= 1
        self.setStateValue('state', 'WAIT')

    def funcTimeAdvance(self):
        return 0 if self.getStateValue('state') == 'GEN' else float('inf')
