from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from SharedData.GlobalVar import GlobalVar
from modeling.experiment.experimental_frame import ExperimentalFrame
from modeling.simulation.simulation_model import SimulationModel


class AMRSimModel(DEVSCoupledModel):

    def __init__(self, objConfiguration):
        super().__init__("AMRSimModel")
        self.objConfiguration = objConfiguration
        g = objConfiguration.getConfiguration
        self.globalVar = GlobalVar(
            isTerminalOn=g("isTerminalOn"),
            equipmentInfo=g("equipmentInfo"),
            seqInfo=g("seqInfo"),
            performanceInfo=g("performanceInfo"),
            vehicleInfo=g("vehicleInfo"),
            numJob=g("numJob"),
            numVehicle=g("numVehicles"),
            objConfiguration=objConfiguration
        )
        self.EF = ExperimentalFrame("EF", self.globalVar)
        SM = SimulationModel("SM", self.globalVar)
        self.addModel(self.EF)
        self.addModel(SM)

        self.addInternalCoupling(self.EF, "job", SM, "job")
        self.addInternalCoupling(SM, "MyManeuverState_O", self.EF, "MyManeuverState_I")
        self.addInternalCoupling(SM, "sourceFree", self.EF, "sourceFree")
        self.addInternalCoupling(SM, "Complete_O", self.EF, "Complete_I")

    def get_iteration_results(self):
        return self.EF.get_data_collector().get_iteration_results()
