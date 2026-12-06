from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from modeling.simulation.PhysicalSystem.atomic.Global_Planner import GlobalPlanner
from modeling.simulation.PhysicalSystem.atomic.Local_Planner import LocalPlanner


class Planner_AMR(DEVSCoupledModel):
    def __init__(self, ID, objConfiguration, globalVar, gpp, lpp):
        super().__init__(ID)
        gpp = GlobalPlanner(ID + '_GPP', objConfiguration, globalVar, gpp)
        lpp = LocalPlanner(ID + '_LPP', objConfiguration, globalVar, lpp)
        self.addModel(gpp)
        self.addModel(lpp)

        for port in ("Task_I", "amrGoCommand", "MyManeuverState_I", "OtherManeuverState_I", "UndockingComplete_I",
                     "MapUpdate_I", "Complete_job_I"):
            self.addInputPort(port)
        for port in ("RequestManeuver_O", "Docking_O", "EquipmentDocking", "UndockingComplete_O", "Complete_O",
                     "GlobalPath_O"):
            self.addOutputPort(port)

        self.addExternalInputCoupling("Task_I", gpp, "Task_I")
        self.addExternalInputCoupling("amrGoCommand", gpp, "amrGoCommand")
        self.addExternalInputCoupling("MyManeuverState_I", gpp, "ManeuverState_I")
        self.addExternalInputCoupling("MyManeuverState_I", lpp, "ManeuverState_I")
        self.addExternalInputCoupling("OtherManeuverState_I", lpp, "OtherManeuverState_I")
        self.addExternalInputCoupling("UndockingComplete_I", lpp, "UndockingComplete_I")
        self.addExternalInputCoupling("MapUpdate_I", gpp, "MapUpdate_I")
        self.addExternalInputCoupling("MapUpdate_I", lpp, "MapUpdate_I")
        self.addExternalInputCoupling("Complete_job_I", lpp, "Complete_job_I")

        self.addInternalCoupling(gpp, "GlobalWaypoint_O", lpp, "GlobalWaypoint_I")
        self.addInternalCoupling(lpp, "Replan", gpp, "Replan")

        for port in ("RequestManeuver_O", "Docking_O", "EquipmentDocking", "UndockingComplete_O", "Complete_O"):
            self.addExternalOutputCoupling(lpp, port, port)
        self.addExternalOutputCoupling(gpp, "GlobalWaypoint_O", "GlobalPath_O")
