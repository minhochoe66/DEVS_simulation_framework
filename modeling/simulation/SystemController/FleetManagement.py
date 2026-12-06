import math
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel


class FleetManagement(DEVSAtomicModel):
    def __init__(self, strID, globalVar):
        super().__init__(strID)
        self.globalVar = globalVar
        self.fleet = {amr: {'x': v.getCoordinates()[0], 'y': v.getCoordinates()[1], 'idle': True}
                      for amr, v in globalVar.getInitVehicleInfo().items()}
        self.commands, self.parked, self.queue = {}, {}, [("fleetInfo", None)]
        self.state = "SEND"

        self.addInputPort("amrPosition")
        self.addInputPort("taskAssign")
        self.addInputPort("undockingComplete_I")
        self.addOutputPort("fleetInfo")
        self.addOutputPort("amrCommand")
        self.addOutputPort("amrGoCommand")
        self.addStateVariable('strID', strID)

    def publish(self):
        self.queue.append(("fleetInfo", None))

    def funcExternalTransition(self, strPort, objEvent):
        if strPort == "amrPosition":
            amr = self.fleet[objEvent.strID]
            amr['x'], amr['y'] = objEvent.x, objEvent.y
            if amr['idle']:
                self.publish()
        elif strPort == "taskAssign":
            amr = objEvent.assignedAMR
            self.fleet[amr]['idle'] = False
            self.commands[amr] = objEvent
            self.parked = {k: v for k, v in self.parked.items() if v != amr}
            self.queue.append(("amrCommand", self.order(objEvent, 'TRANSPORT', objEvent.fromLocation)))
            self.publish()
        elif strPort == "undockingComplete_I":
            amr, location, job, phase = objEvent
            if phase == "TO_FROM":
                command = self.commands[amr]
                station = command.getDestEquipmentID()
                if station in self.parked:
                    self.queue.append(("amrGoCommand", self.give_way(self.parked.pop(station))))
                out = self.globalVar.getEquipmentInfoByID(location).outputPort
                self.queue.append(("amrCommand", self.order(command, 'TRANSPORT_NEXT', out)))
            else:
                self.fleet[amr]['idle'] = True
                self.commands.pop(amr, None)
                if phase == "TO_DESTINATION" and self.globalVar.getEquipmentInfoByID(location).strType == "SINK":
                    self.queue.append(("amrGoCommand", self.give_way(amr)))
                elif phase == "TO_DESTINATION":
                    self.parked[location] = amr
                self.publish()
        if self.state == "WAIT" and self.queue:
            self.state = "SEND"
        else:
            self.continueTimeAdvance()

    def funcOutput(self):
        if self.state == "SEND":
            port, message = self.queue[0]
            if port == "fleetInfo":
                message = {amr: dict(s) for amr, s in self.fleet.items()}
            self.addOutputEvent(port, message)

    def funcInternalTransition(self):
        self.queue.pop(0)
        self.state = "SEND" if self.queue else "WAIT"

    def funcTimeAdvance(self):
        return 0 if self.state == "SEND" else float('inf')

    def order(self, command, action, origin):
        return {'amrID': command.assignedAMR, 'jobID': command.jobID, 'commandID': command.commandID,
                'fromPosition': origin['position'], 'toPosition': command.getToPosition(),
                'fromNodeID': origin['nodeID'], 'toNodeID': command.getToNodeID(), 'action': action}

    def give_way(self, amr):
        position = (self.fleet[amr]['x'], self.fleet[amr]['y'])
        area = min(self.globalVar.getWaitingAreaInfo().values(),
                   key=lambda a: math.dist(position, (a.position['x'], a.position['y'])))
        return {'amrID': amr, 'action': 'GO_WAITING', 'x': area.position['x'], 'y': area.position['y'],
                'areaID': area.strAreaID}
