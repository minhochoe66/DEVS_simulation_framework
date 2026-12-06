from SimulationEngine.ClassicDEVS.DEVSCoupledModel import DEVSCoupledModel
from modeling.experiment.atomic.Navigation_generator import Navigation_generator
from modeling.experiment.atomic.Navigation_transducer import Navigation_transducer


class NavigationFrame(DEVSCoupledModel):

    def __init__(self, ID, objConfiguration, globalVar, scenario):
        super().__init__(ID)
        generator = Navigation_generator("generator", objConfiguration, "AMR", scenario)
        self.transducer = Navigation_transducer("transducer", objConfiguration, globalVar, scenario)
        self.addModel(generator)
        self.addModel(self.transducer)

        for port in ("ManeuverState_I", "ObstacleState_I", "GlobalPath_I", "Complete_I"):
            self.addInputPort(port)
        for port in ("amrGoCommand", "MapUpdate_O", "Stop_O"):
            self.addOutputPort(port)

        for model in (generator, self.transducer):
            self.addExternalInputCoupling("ManeuverState_I", model, "ManeuverState_I")
        for port in ("ObstacleState_I", "GlobalPath_I", "Complete_I"):
            self.addExternalInputCoupling(port, self.transducer, port)

        self.addInternalCoupling(generator, "MapUpdate_O", self.transducer, "MapUpdate_I")
        self.addInternalCoupling(self.transducer, "Stop_O", generator, "Complete_job_I")

        self.addExternalOutputCoupling(generator, "amrGoCommand", "amrGoCommand")
        self.addExternalOutputCoupling(generator, "MapUpdate_O", "MapUpdate_O")
        self.addExternalOutputCoupling(self.transducer, "Stop_O", "Stop_O")
