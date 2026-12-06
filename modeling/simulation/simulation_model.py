import numpy as np
from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from modeling.simulation.PhysicalSystem.Equipment import Equipment
from modeling.simulation.SystemController.SystemController import SystemController
from modeling.simulation.PhysicalSystem.Vehicle import AMR


class SimulationModel(DEVSCoupledModel):

    def __init__(self, ID, globalVar):
        super().__init__(ID)
        config = globalVar.objConfiguration
        self.addInputPort("job")
        for port in ("MyManeuverState_O", "sourceFree", "Complete_O"):
            self.addOutputPort(port)

        controller = SystemController("SystemController", globalVar)
        vehicles = [AMR(vehicleID, config, globalVar, config.getConfiguration("gpp"), config.getConfiguration("lpp"))
                    for vehicleID in globalVar.getVehicleInfo()]
        equipment = [Equipment(info.strEquipmentID, globalVar, info,
                               np.random.default_rng([config.getConfiguration("seed"), k]))
                     for k, info in enumerate(globalVar.getEquipmentInfo().values())]
        for model in [controller] + vehicles + equipment:
            self.addModel(model)
        self.addExternalOutputCoupling(controller, "Complete_job_O", "Complete_O")

        for amr in vehicles:
            self.addInternalCoupling(amr, "MyManeuverState_O", controller, "amrPosition")
            self.addInternalCoupling(amr, "UndockingComplete_O", controller, "undockingComplete_I")
            self.addInternalCoupling(controller, "amrCommand", amr, "amrCommand")
            self.addInternalCoupling(controller, "amrGoCommand", amr, "amrGoCommand")
            self.addInternalCoupling(controller, "Complete_job_O", amr, "Complete_job_I")
            self.addExternalOutputCoupling(amr, "MyManeuverState_O", "MyManeuverState_O")
            for other in vehicles:
                if other is not amr:
                    self.addInternalCoupling(other, "MyManeuverState_O", amr, "OtherManeuverState_I")
            for eq in equipment:
                self.addInternalCoupling(amr, "EquipmentDocking", eq, "EquipmentDocking")
                self.addInternalCoupling(eq, "UndockingComplete", amr, "UndockingComplete_I")

        for eq in equipment:
            self.addInternalCoupling(eq, "informDone", controller, "informDone")
            self.addInternalCoupling(eq, "informFree", controller, "informFree")
            if eq.info.strType == "SOURCE":
                self.addExternalInputCoupling("job", eq, "job")
                self.addExternalOutputCoupling(eq, "informFree", "sourceFree")
