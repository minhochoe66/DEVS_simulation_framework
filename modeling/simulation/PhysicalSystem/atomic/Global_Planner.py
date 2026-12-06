import math
import time
from shapely.geometry import Point, Polygon, LineString, box
from SimulationEngine.ClassicDEVS.DEVSAtomicModel import DEVSAtomicModel
from modeling.Message.MsgManeuverState import MsgManeuverState
from Algorithm.PathPlanning.global_path.A_star import A_star
from Algorithm.PathPlanning.global_path.Theta_star import Theta_star
from Algorithm.PathPlanning.global_path.RRT import RRT
from Algorithm.PathPlanning.global_path.PRM import PRM
from Algorithm.PathPlanning.global_path.ACO import ACO
from Algorithm.PathPlanning.global_path.GA import GA

GLOBAL_PLANNERS = {"A_star": A_star, "Theta_star": Theta_star, "RRT": RRT, "PRM": PRM, "ACO": ACO, "GA": GA}


class GlobalPlanner(DEVSAtomicModel):
    def __init__(self, ID, objConfiguration, globalVar, algorithm):
        super().__init__(ID)
        self.globalVar = globalVar
        self.vehicleID = ID.split('_', 1)[0]
        self.algorithm = GLOBAL_PLANNERS[algorithm]
        g = objConfiguration.getConfiguration
        self.radius, self.margins = g("robot_radius"), (g("robot_radius") + g("safety_margin"),
                                                          g("robot_radius") + g("static_margin"))
        self.obstacles = []
        for obs in globalVar.getObstacleInfo():
            p, b = obs['position'], obs['boundingBox']
            self.add_obstacle((p['x'] - b['width'] / 2, p['y'] - b['height'] / 2,
                               p['x'] + b['width'] / 2, p['y'] + b['height'] / 2), obs.get('nodeID'))
        self.position = tuple(globalVar.getInitVehicleInfo()[self.vehicleID].getCoordinates())
        self.goal, self.goalNode, self.phase, self.job, self.path = None, None, None, None, []

        self.addInputPort("Task_I")
        self.addInputPort("amrGoCommand")
        self.addInputPort("ManeuverState_I")
        self.addInputPort("Replan")
        self.addInputPort("MapUpdate_I")
        self.addOutputPort("GlobalWaypoint_O")
        self.addStateVariable("state", "INIT")

    def add_obstacle(self, rect, node=None):
        self.obstacles.append((box(*rect), node))

    def funcExternalTransition(self, strPort, objEvent):
        state = self.getStateValue("state")
        if strPort == "ManeuverState_I" and objEvent.strID == self.vehicleID:
            self.position = (objEvent.x, objEvent.y)
            self.continueTimeAdvance()
        elif strPort == "Task_I" and objEvent['amrID'] == self.vehicleID:
            leg = 'from' if objEvent.get('action') == 'TRANSPORT' else 'to'
            position = objEvent[leg + 'Position']
            self.goal, self.goalNode = (position['x'], position['y']), objEvent[leg + 'NodeID']
            self.phase, self.job = ("TO_FROM" if leg == 'from' else "TO_DESTINATION"), objEvent['jobID']
            self.setStateValue("state", "GPP")
        elif strPort == "amrGoCommand" and objEvent['amrID'] == self.vehicleID:
            waiting = objEvent.get('action') == 'GO_WAITING'
            self.goal, self.goalNode = (objEvent['x'], objEvent['y']), objEvent.get('areaID')
            self.phase, self.job = ("WAITING" if waiting else None), None
            self.setStateValue("state", "GPP")
        elif strPort == "Replan" and objEvent.strID.split('_', 1)[0] == self.vehicleID and self.goal is not None:
            self.setStateValue("state", "GPP")
        elif strPort == "MapUpdate_I":
            self.add_obstacle(objEvent)
            route = LineString([self.position] + self.path) if self.path else None
            if state == "PLAN" and route is not None and route.intersects(self.obstacles[-1][0]):
                self.setStateValue("state", "GPP")
            else:
                self.continueTimeAdvance()
        else:
            self.continueTimeAdvance()

    def funcInternalTransition(self):
        if self.getStateValue("state") == "GPP":
            self.path = self.plan()
            self.setStateValue("state", "SEND_PATH")
        else:
            self.setStateValue("state", "PLAN")

    def funcOutput(self):
        if self.getStateValue("state") == "SEND_PATH":
            self.addOutputEvent("GlobalWaypoint_O", MsgManeuverState(
                self.vehicleID + '_GPP', self.path[0][0], self.path[0][1], path=self.path,
                transportPhase=self.phase, goalNodeID=self.goalNode, jobID=self.job))

    def funcTimeAdvance(self):
        return 0 if self.getStateValue("state") in ("GPP", "SEND_PATH") else float('inf')

    def plan(self):
        start, goal = Point(self.position), Point(self.goal)
        boxes = [raw for raw, node in self.obstacles
                 if not (node is not None and node == self.goalNode or raw.contains(start) or raw.contains(goal))]
        begin = time.perf_counter()
        for margin in self.margins:
            polygons = [raw.buffer(min(margin, raw.distance(start) - 1e-3, raw.distance(goal) - 1e-3)) for raw in boxes]
            if line_of_sight(self.position, self.goal, polygons):
                path = [self.goal]
                break
            raw = self.algorithm(self.position, self.goal, polygons)
            path = simplify_path_with_los(raw, polygons)[1:] if raw else []
            route = [self.position] + list(path)
            if path and math.dist(path[-1], self.goal) < self.radius and \
                    all(line_of_sight(a, b, polygons) for a, b in zip(route[:-1], route[1:])):
                break
        self.globalVar.GlobalPlanner_algorithm_time += time.perf_counter() - begin
        self.globalVar.GlobalPlanner_call_count += 1
        path = [tuple(map(float, p)) for p in path]
        return path if path and path[-1] == self.goal else path + [self.goal]


def simplify_path_with_los(path, terrain_polygons):
    if not path or len(path) < 2:
        return path
    simplified_path = [path[0]]
    current_index = 0
    while current_index < len(path) - 1:
        last_visible = current_index + 1
        for next_index in range(current_index + 2, len(path)):
            if line_of_sight(path[current_index], path[next_index], terrain_polygons):
                last_visible = next_index
            else:
                break
        simplified_path.append(path[last_visible])
        current_index = last_visible
    if simplified_path[-1] != path[-1]:
        simplified_path.append(path[-1])
    return simplified_path


def line_of_sight(p1, p2, terrain_polygons):
    line = LineString([p1, p2])
    return not any(line.intersects(polygon if isinstance(polygon, Polygon) else Polygon(polygon))
                   for polygon in terrain_polygons)
