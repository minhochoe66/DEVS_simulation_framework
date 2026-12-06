from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from modeling.experiment.atomic.Data_generator import Data_generator
from modeling.experiment.atomic.Data_collector import Data_collector


class ExperimentalFrame(DEVSCoupledModel):

    def __init__(self, ID, globalVar):
        super().__init__(ID)
        data_generator = Data_generator("data_generator", globalVar)
        self.data_collector = Data_collector("data_collector", globalVar)
        self.addModel(data_generator)
        self.addModel(self.data_collector)

        self.addInputPort("MyManeuverState_I")
        self.addInputPort("sourceFree")
        self.addInputPort("Complete_I")
        self.addOutputPort("job")

        self.addExternalOutputCoupling(data_generator, "job", "job")
        self.addExternalInputCoupling("sourceFree", data_generator, "sourceFree")
        self.addExternalInputCoupling("MyManeuverState_I", self.data_collector, "MyManeuverState_I")
        self.addExternalInputCoupling("Complete_I", self.data_collector, "Complete_I")

    def get_data_collector(self):
        return self.data_collector
