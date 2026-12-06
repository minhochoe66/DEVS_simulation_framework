from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from modeling.simulation.SystemController.FleetManagement import FleetManagement
from modeling.simulation.SystemController.Scheduler import Scheduler


class SystemController(DEVSCoupledModel):
    def __init__(self, ID, globalVar):
        super().__init__(ID)
        fleetManagement = FleetManagement("FleetManagement", globalVar)
        scheduler = Scheduler("Scheduler", globalVar)
        self.addModel(fleetManagement)
        self.addModel(scheduler)

        for port in ("amrPosition", "informDone", "informFree", "undockingComplete_I"):
            self.addInputPort(port)
        for port in ("amrCommand", "amrGoCommand", "Complete_job_O"):
            self.addOutputPort(port)

        self.addExternalInputCoupling("amrPosition", fleetManagement, "amrPosition")
        self.addExternalInputCoupling("undockingComplete_I", fleetManagement, "undockingComplete_I")
        self.addExternalInputCoupling("informDone", scheduler, "informDone")
        self.addExternalInputCoupling("informFree", scheduler, "informFree")

        self.addInternalCoupling(fleetManagement, "fleetInfo", scheduler, "fleetInfo")
        self.addInternalCoupling(scheduler, "taskAssign", fleetManagement, "taskAssign")

        self.addExternalOutputCoupling(fleetManagement, "amrCommand", "amrCommand")
        self.addExternalOutputCoupling(fleetManagement, "amrGoCommand", "amrGoCommand")
        self.addExternalOutputCoupling(scheduler, "Complete_job_O", "Complete_job_O")
