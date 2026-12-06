import math
from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from SharedData.GlobalVar import GlobalVar
from modeling.experiment.navigation_frame import NavigationFrame
from modeling.simulation.navigation_model import NavigationModel


class NavigationSimModel(DEVSCoupledModel):

    def __init__(self, objConfiguration, scenario, gpp, lpp):
        super().__init__("NavigationSimModel")
        self.objConfiguration = objConfiguration
        (sx, sy), (gx, gy) = scenario['start'], scenario['goal']
        objConfiguration.addConfiguration("staticObstacles", [
            {'position': {'x': (r[0] + r[2]) / 2, 'y': (r[1] + r[3]) / 2},
             'boundingBox': {'width': r[2] - r[0], 'height': r[3] - r[1]}} for r in scenario['rects']])
        self.globalVar = GlobalVar(False, [], [], [{}], [{'vehicleID': "AMR", 'coordinates': [sx, sy],
                                                           'yaw': math.atan2(gy - sy, gx - sx)}], 0, 1, objConfiguration)
        self.EF = NavigationFrame("EF", objConfiguration, self.globalVar, scenario)
        SM = NavigationModel("SM", objConfiguration, self.globalVar, scenario, gpp, lpp)
        self.addModel(self.EF)
        self.addModel(SM)

        self.addInternalCoupling(self.EF, "amrGoCommand", SM, "amrGoCommand")
        self.addInternalCoupling(self.EF, "MapUpdate_O", SM, "MapUpdate_I")
        self.addInternalCoupling(self.EF, "Stop_O", SM, "Complete_job_I")
        self.addInternalCoupling(SM, "MyManeuverState_O", self.EF, "ManeuverState_I")
        self.addInternalCoupling(SM, "ObstacleState_O", self.EF, "ObstacleState_I")
        self.addInternalCoupling(SM, "GlobalPath_O", self.EF, "GlobalPath_I")
        self.addInternalCoupling(SM, "Complete_O", self.EF, "Complete_I")

    def get_iteration_results(self):
        return self.EF.transducer.get_iteration_results()
