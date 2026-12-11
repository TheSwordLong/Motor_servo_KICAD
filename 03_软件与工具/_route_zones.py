from pathlib import Path

import pcbnew


MM = 1_000_000
BOARD_PATH = (Path(__file__).resolve().parents[1] / '01_硬件设计') / "_route_work.kicad_pcb"


board = pcbnew.LoadBoard(str(BOARD_PATH))
print("loaded", flush=True)
nets = board.GetNetsByName()
front = board.GetLayerID("F.Cu")
back = board.GetLayerID("B.Cu")
inner_ground = board.GetLayerID("In1.Cu")
drawings = board.GetLayerID("User.Drawings")

# The Specctra session keeps the zone layer id but can report a stale display name.
base_zone = list(board.Zones())[0]
base_zone.UnFill()
base_zone.SetLayer(inner_ground)
board.SetLayerType(inner_ground, pcbnew.LT_POWER)
print("base zone fixed", flush=True)

# The Margin rectangle was a placement guide, not a second board edge.
for item in board.GetDrawings():
    if item.GetLayerName() == "Margin":
        item.SetLayer(drawings)
print("margin moved", flush=True)


def add_zone(net_name, layer, polygon, priority=0, solid=False):
    zone = pcbnew.ZONE(board)
    zone.SetLayer(layer)
    zone.SetNetCode(nets[net_name].GetNetCode())
    zone.SetAssignedPriority(priority)
    zone.SetLocalClearance(round(0.20 * MM))
    zone.SetPadConnection(
        pcbnew.ZONE_CONNECTION_FULL if solid else pcbnew.ZONE_CONNECTION_THERMAL
    )
    zone.SetThermalReliefGap(round(0.25 * MM))
    zone.SetThermalReliefSpokeWidth(round(0.30 * MM))
    zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    zone.AddPolygon(polygon.COutline(0))
    board.Add(zone)
    return zone


def rectangle(x1, y1, x2, y2):
    polygon = pcbnew.SHAPE_POLY_SET()
    outline = polygon.NewOutline()
    for x, y in ((x1, y1), (x2, y1), (x2, y2), (x1, y2)):
        polygon.Append(round(x * MM), round(y * MM), outline)
    return polygon


# Ground pours on both outer layers; the solid In1.Cu plane remains the reference plane.
board_outline = pcbnew.SHAPE_POLY_SET()
if not board.GetBoardPolygonOutlines(board_outline, False, None, False, False):
    raise RuntimeError("Board outline is not a valid closed polygon")
board_outline.Deflate(
    round(0.50 * MM),
    pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS,
    round(0.01 * MM),
)
print("outline ready", flush=True)
add_zone("GND", front, pcbnew.SHAPE_POLY_SET(board_outline), 0)
print("front ground added", flush=True)
add_zone("GND", back, pcbnew.SHAPE_POLY_SET(board_outline), 0)
print("back ground added", flush=True)

# High-priority local power copper joins the few dense pad groups the router could not finish.
add_zone("+3.3V", front, rectangle(133.7, 80.0, 150.0, 91.2), 2, True)
add_zone("+5V", front, rectangle(173.0, 88.3, 178.5, 108.6), 2, True)
print("power zones added", flush=True)

# FreeRouting uses 0.15 mm only for short dense fanout neck-downs.
board.GetDesignSettings().m_TrackMinWidth = round(0.15 * MM)

pcbnew.ZONE_FILLER(board).Fill(board.Zones())
print("zones filled", flush=True)
pcbnew.SaveBoard(str(BOARD_PATH), board)
print(f"Filled {len(list(board.Zones()))} copper zones")
