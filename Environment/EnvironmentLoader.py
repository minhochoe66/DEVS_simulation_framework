from SimulationEngine.Utility.Configurator import Configurator
import json


class EnvironmentLoader:
    def __init__(self, strPath, lstFileNames):
        objConfiguration = Configurator()

        for fName in lstFileNames:
            strFileName = strPath + fName + ".json"

            with open(strFileName, 'r', encoding='utf-8') as json_file:
                objData = json.load(json_file)

                if objData["fileName"] == "map":
                    # Equipment, filtered by numStages
                    numStages = objConfiguration.getConfiguration("numStages")
                    if numStages is None:
                        numStages = 3  # default: every stage

                    filteredEquipmentInfo = self.filterEquipmentByStages(
                        objData["equipmentInfo"], numStages)

                    objConfiguration.addConfiguration(
                        "equipmentInfo", filteredEquipmentInfo)

                    # Waiting areas, filtered and repositioned the same way
                    if "WatingareaInfo" in objData:
                        filteredWaitingAreas = self.filterWaitingAreasByStages(
                            objData["WatingareaInfo"], numStages)
                        objConfiguration.addConfiguration(
                            "watingAreaInfo", filteredWaitingAreas)

                elif objData["fileName"] == "processInfo":
                    # Process sequences and machine performance factors
                    numStages = objConfiguration.getConfiguration("numStages")
                    if numStages is None:
                        numStages = 3  # default

                    filteredSeqInfo = self.filterSequenceByStages(
                        objData["seqInfo"], numStages)

                    objConfiguration.addConfiguration(
                        "seqInfo", filteredSeqInfo)
                    objConfiguration.addConfiguration(
                        "performanceInfo", objData["performanceInfo"])

                elif objData["fileName"] == "vehicleInfo":
                    # Robots and their motion parameters
                    objConfiguration.addConfiguration(
                        "vehicleInfo", objData["vehicleInfo"])
                    objConfiguration.addConfiguration(
                        "vehicleParam", objData["vehicleParam"])

                    # also promote each parameter to a top-level key, so models can read it directly
                    for key, value in objData["vehicleParam"].items():
                        objConfiguration.addConfiguration(key, value)

                else:
                    for key, value in objData.items():
                        objConfiguration.addConfiguration(key, value)

        self.objConfiguration = objConfiguration

    def filterEquipmentByStages(self, equipmentInfo, numStages):
        """Filter the intermediate stages by numStages and shift the SINK to match.

        numStages is 1, 2 or 3, giving A-B-OUT, A-B-C-OUT or A-B-C-D-OUT.
        The SINK sits at x = 70 + numStages * 60 so the layout stays proportionate.
        """
        import copy

        # stage ordinal: B=1, C=2, D=3
        stageMapping = {
            "STAGE_B": 1,
            "STAGE_C": 2,
            "STAGE_D": 3
        }

        filtered = []
        for equipment in equipmentInfo:
            eq_copy = copy.deepcopy(equipment)
            stageID = eq_copy.get("stageID", "")
            equipmentID = eq_copy.get("equipmentID", "")

            # STAGE_A is always kept, at a fixed position
            if stageID == "STAGE_A":
                filtered.append(eq_copy)

            # the SINK is always kept, but moved
            elif stageID == "STAGE_OUT":
                # numStages 1, 2, 3 -> x = 130, 190, 250
                out_x_base = 70 + (numStages * 60)

                if eq_copy.get("inputPort"):
                    eq_copy["inputPort"]["position"]["x"] = out_x_base
                if eq_copy.get("outputPort"):
                    eq_copy["outputPort"]["position"]["x"] = out_x_base + 10
                if eq_copy.get("workPosition"):
                    eq_copy["workPosition"]["position"]["x"] = out_x_base + 5

                filtered.append(eq_copy)

            # a waiting area survives only if its stage does
            elif eq_copy.get("processType") == "WAITING_AREA":
                should_include = False

                if equipmentID.startswith("WAIT_B") and numStages >= 1:
                    should_include = True
                elif equipmentID.startswith("WAIT_C") and numStages >= 2:
                    should_include = True
                elif equipmentID.startswith("WAIT_D") and numStages >= 3:
                    should_include = True
                elif equipmentID.startswith("WAIT_OUT"):
                    should_include = True
                    # WAIT_OUT sits 20 beyond OUT_OUT
                    out_x_base = 70 + (numStages * 60)
                    if eq_copy.get("workPosition"):
                        eq_copy["workPosition"]["position"]["x"] = out_x_base + 10 + 20

                if should_include:
                    filtered.append(eq_copy)

            # intermediate stages
            elif stageID in stageMapping:
                if stageMapping[stageID] <= numStages:
                    filtered.append(eq_copy)

        return filtered

    def filterWaitingAreasByStages(self, waitingAreaInfo, numStages):
        """Filter the waiting areas by numStages and reposition them to match."""
        import copy

        # the stage each waiting area belongs to
        areaStageMapping = {
            "WAITING_AREA_A": 0,      # always kept
            "WAITING_AREA_B": 1,
            "WAITING_AREA_C": 2,
            "WAITING_AREA_D": 3,
            "WAITING_AREA_OUT": 0     # always kept, only repositioned
        }

        filtered = []
        for area in waitingAreaInfo:
            area_copy = copy.deepcopy(area)
            areaID = area_copy.get("areaID", "")

            # the areaID prefix identifies the stage
            area_stage = None
            for prefix, stage in areaStageMapping.items():
                if areaID.startswith(prefix):
                    area_stage = stage
                    break

            if area_stage is not None:
                # the STAGE_A waiting area is always kept
                if areaID.startswith("WAITING_AREA_A"):
                    filtered.append(area_copy)

                # the SINK waiting area is always kept, but moved
                elif areaID.startswith("WAITING_AREA_OUT"):
                    out_x_base = 70 + (numStages * 60)
                    area_copy["position"]["x"] = out_x_base + \
                        10 + 15  # 15 beyond OUT_OUT, which is itself +10
                    filtered.append(area_copy)

                # B, C and D are filtered by numStages
                elif area_stage <= numStages:
                    filtered.append(area_copy)

        return filtered

    def filterSequenceByStages(self, seqInfo, numStages):
        """Trim each process sequence to numStages."""
        # the stage each process type belongs to
        processStageMapping = {
            "PROCESS_B1": 1, "PROCESS_B2": 1, "PROCESS_B3": 1,
            "PROCESS_C1": 2, "PROCESS_C2": 2, "PROCESS_C3": 2,
            "PROCESS_D1": 3, "PROCESS_D2": 3, "PROCESS_D3": 3
        }

        filtered = []
        for seq in seqInfo:
            filteredSequence = []
            for processType in seq["sequenceList"]:
                # SOURCE and SINK are always kept
                if processType == "SOURCE" or processType == "SINK":
                    filteredSequence.append(processType)
                # intermediate stages are filtered by numStages
                elif processType in processStageMapping:
                    if processStageMapping[processType] <= numStages:
                        filteredSequence.append(processType)

            filtered.append({
                "seqNum": seq["seqNum"],
                "sequenceList": filteredSequence
            })

        return filtered

    def getConfiguration(self):
        return self.objConfiguration
