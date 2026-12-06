from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from modeling.simulation.PhysicalSystem.atomic.Maneuver import Maneuver
from modeling.simulation.PhysicalSystem.Vehicle_Planner import Planner_AMR
from modeling.simulation.PhysicalSystem.atomic.Sensor import Sensor


class AMR(DEVSCoupledModel):
    def __init__(self, ID, objConfiguration, globalVar, gpp, lpp):
        super().__init__(ID)
        sensor = Sensor(ID + '_sensor', objConfiguration)
        maneuver = Maneuver(ID + '_maneuver', objConfiguration, globalVar)
        planner = Planner_AMR(ID + '_planner_amr', objConfiguration, globalVar, gpp, lpp)
        self.addModel(sensor)
        self.addModel(maneuver)
        self.addModel(planner)

        for port in ("amrCommand", "amrGoCommand", "OtherManeuverState_I", "UndockingComplete_I", "MapUpdate_I",
                     "Complete_job_I"):
            self.addInputPort(port)
        for port in ("MyManeuverState_O", "EquipmentDocking", "UndockingComplete_O", "Complete_O", "GlobalPath_O"):
            self.addOutputPort(port)

        self.addExternalInputCoupling("amrCommand", planner, "Task_I")
        self.addExternalInputCoupling("amrGoCommand", planner, "amrGoCommand")
        self.addExternalInputCoupling("OtherManeuverState_I", sensor, "OtherManeuverState_I")
        self.addExternalInputCoupling("UndockingComplete_I", planner, "UndockingComplete_I")
        self.addExternalInputCoupling("MapUpdate_I", planner, "MapUpdate_I")
        for model in (sensor, maneuver, planner):
            self.addExternalInputCoupling("Complete_job_I", model, "Complete_job_I")

        self.addInternalCoupling(planner, "RequestManeuver_O", maneuver, "RequestManeuver_I")
        self.addInternalCoupling(planner, "Docking_O", maneuver, "Docking_I")
        self.addInternalCoupling(planner, "Complete_O", maneuver, "Complete_I")
        self.addInternalCoupling(maneuver, "MyManeuverState_O", planner, "MyManeuverState_I")
        self.addInternalCoupling(sensor, "OtherManeuverState_O", planner, "OtherManeuverState_I")

        self.addExternalOutputCoupling(maneuver, "MyManeuverState_O", "MyManeuverState_O")
        for port in ("EquipmentDocking", "UndockingComplete_O", "Complete_O", "GlobalPath_O"):
            self.addExternalOutputCoupling(planner, port, port)
