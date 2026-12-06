import csv
import math
import numpy as np
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel


class Data_collector(DEVSAtomicModel):
    def __init__(self, ID, globalVar):
        super().__init__(ID)
        self.globalVar = globalVar
        self.trajectoryFile = globalVar.objConfiguration.getConfiguration("trajectoryFile")
        self.sink = next(eq for eq, info in globalVar.getEquipmentInfo().items() if info.strType == "SINK")
        self.odometer, self.positions, self.separation, self.rows, self.finish = {}, {}, math.inf, [], None

        self.addInputPort('MyManeuverState_I')
        self.addInputPort('Complete_I')
        self.addStateVariable('state', 'COLLECT')

    def funcExternalTransition(self, strPort, objEvent):
        if strPort == 'MyManeuverState_I':
            self.odometer[objEvent.strID] = objEvent.odometer
            self.positions[objEvent.strID] = (objEvent.x, objEvent.y)
            self.separation = min([self.separation] + [math.dist((objEvent.x, objEvent.y), p)
                                                       for k, p in self.positions.items() if k != objEvent.strID])
            if self.trajectoryFile:
                self.rows.append((round(self.getTime(), 3), objEvent.strID, objEvent.x, objEvent.y, objEvent.yaw,
                                  objEvent.lin_vel))
        elif strPort == 'Complete_I':
            self.finish = self.getTime()
            self.setStateValue('state', 'DONE')

    def funcOutput(self):
        pass

    def funcInternalTransition(self):
        pass

    def funcTimeAdvance(self):
        return float('inf')

    def get_iteration_results(self):
        jobs = self.globalVar.getTargetJobs().values()
        lead = [j.dictOutTime[self.sink] - next(iter(j.dictStartTime.values())) for j in jobs if self.sink in j.dictOutTime]
        distance = list(self.odometer.values())
        if self.trajectoryFile:
            with open(self.trajectoryFile, 'w', newline='') as f:
                csv.writer(f).writerows([('time', 'vehicle', 'x', 'y', 'yaw', 'speed')] + self.rows)
        return {
            'completed_jobs': len(lead),
            'incomplete_jobs': len(jobs) - len(lead),
            'lead_time': float(np.mean(lead)) if lead else float('nan'),
            'makespan': self.finish if self.finish is not None else self.getTime(),
            'travel_distance': float(np.mean(distance)) if distance else 0.0,
            'total_distance': float(np.sum(distance)),
            'min_separation': self.separation,
            'gpp_time': self.globalVar.GlobalPlanner_algorithm_time,
            'gpp_calls': self.globalVar.GlobalPlanner_call_count,
            'lpp_time': self.globalVar.LocalPlanner_algorithm_time,
            'lpp_calls': self.globalVar.LocalPlanner_call_count,
        }
