from pathlib import Path

import pcbnew


MM = 1_000_000
ROOT = (Path(__file__).resolve().parents[1] / '01_硬件设计')
SOURCE = ROOT / "GD32F303.kicad_pcb"
WORK = ROOT / "_route_work.kicad_pcb"
DSN = ROOT / "_route_input.dsn"


def make_netclass(name, width, clearance=0.20, via_diameter=0.80, via_drill=0.40,
                  diff_width=0.20, diff_gap=0.20):
    netclass = pcbnew.NETCLASS(name, True)
    netclass.SetTrackWidth(round(width * MM))
    netclass.SetClearance(round(clearance * MM))
    netclass.SetViaDiameter(round(via_diameter * MM))
    netclass.SetViaDrill(round(via_drill * MM))
    netclass.SetDiffPairWidth(round(diff_width * MM))
    netclass.SetDiffPairGap(round(diff_gap * MM))
    return netclass


board = pcbnew.LoadBoard(str(SOURCE))
settings = board.GetDesignSettings().m_NetSettings

default = settings.GetDefaultNetclass()
default.SetTrackWidth(round(0.20 * MM))
default.SetClearance(round(0.20 * MM))
default.SetViaDiameter(round(0.60 * MM))
default.SetViaDrill(round(0.30 * MM))
default.SetDiffPairWidth(round(0.20 * MM))
default.SetDiffPairGap(round(0.20 * MM))

classes = {
    "GND": make_netclass("GND", 0.40),
    "Power": make_netclass("Power", 0.50),
    "Bus": make_netclass("Bus", 0.25),
    "USB_Diff": make_netclass("USB_Diff", 0.20, diff_gap=0.15),
}
for class_name, netclass in classes.items():
    settings.SetNetclass(class_name, netclass)

assignments = {
    "GND": ["GND"],
    "Power": ["+5V", "+3.3V", "+3V3", "+5V_ISO", "+3V3_ISO", "VBAT"],
    "Bus": [
        "/CAN/CANH", "/CAN/CANL", "/RS485/RS485A", "/RS485/RS485B",
        "/Motor_Comm/CANH", "/Motor_Comm/CANL",
    ],
    "USB_Diff": [
        "/MCU_Core/USB_TTL_CH340/DP", "/MCU_Core/USB_TTL_CH340/DN",
        "/MCU_Core/USB_TTL_CH340/DP2", "/MCU_Core/USB_TTL_CH340/DN2",
    ],
}
settings.ClearNetclassPatternAssignments()
for class_name, nets in assignments.items():
    for net_name in nets:
        settings.SetNetclassPatternAssignment(net_name, class_name)
settings.RecomputeEffectiveNetclasses()
board.SynchronizeNetsAndNetClasses(True)

# Four-layer commercial stack: top signal / solid GND plane / inner signal-power / bottom signal.
inner_ground = board.GetLayerID("In1.Cu")
board.SetLayerType(inner_ground, pcbnew.LT_POWER)

outline = pcbnew.SHAPE_POLY_SET()
if not board.GetBoardPolygonOutlines(outline, False, None, False, False):
    raise RuntimeError("Board outline is not a valid closed polygon")
outline.Deflate(
    round(0.50 * MM),
    pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS,
    round(0.01 * MM),
)

ground_net = board.GetNetsByName()["GND"]
zone = pcbnew.ZONE(board)
zone.SetLayer(inner_ground)
zone.SetNetCode(ground_net.GetNetCode())
zone.SetLocalClearance(round(0.20 * MM))
zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
zone.SetThermalReliefGap(round(0.25 * MM))
zone.SetThermalReliefSpokeWidth(round(0.30 * MM))
zone.SetOutline(outline)
board.Add(zone)

pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(str(WORK), board)
if not pcbnew.ExportSpecctraDSN(board, str(DSN)):
    raise RuntimeError("Specctra DSN export failed")

print(f"Prepared {WORK.name}")
print(f"Exported {DSN.name}")
print("GND zone filled")
