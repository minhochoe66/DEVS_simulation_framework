from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from modeling.simulation.PhysicalSystem.Vehicle import AMR
from modeling.simulation.PhysicalSystem.atomic.ObstacleField import ObstacleField


class NavigationModel(DEVSCoupledModel):

    def __init__(self, ID, objConfiguration, globalVar, scenario, gpp, lpp):
        super().__init__(ID)
        amr = AMR("AMR", objConfiguration, globalVar, gpp, lpp)
        obstacles = ObstacleField("OBS", objConfiguration, scenario['obstacles'], scenario['rects'], scenario['rng'])
        self.addModel(amr)
        self.addModel(obstacles)

        for port in ("amrGoCommand", "MapUpdate_I", "Complete_job_I"):
            self.addInputPort(port)
        for port in ("MyManeuverState_O", "ObstacleState_O", "GlobalPath_O", "Complete_O"):
            self.addOutputPort(port)

        self.addExternalInputCoupling("amrGoCommand", amr, "amrGoCommand")
        for model in (amr, obstacles):
            self.addExternalInputCoupling("MapUpdate_I", model, "MapUpdate_I")
            self.addExternalInputCoupling("Complete_job_I", model, "Complete_job_I")

        self.addInternalCoupling(obstacles, "ObstacleState_O", amr, "OtherManeuverState_I")
        self.addInternalCoupling(amr, "MyManeuverState_O", obstacles, "ManeuverState_I")

        self.addExternalOutputCoupling(amr, "MyManeuverState_O", "MyManeuverState_O")
        self.addExternalOutputCoupling(obstacles, "ObstacleState_O", "ObstacleState_O")
        self.addExternalOutputCoupling(amr, "GlobalPath_O", "GlobalPath_O")
        self.addExternalOutputCoupling(amr, "Complete_O", "Complete_O")
