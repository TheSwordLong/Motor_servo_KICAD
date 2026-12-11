from pathlib import Path

import pcbnew


MM = 1_000_000
BOARD_PATH = (Path(__file__).resolve().parents[1] / '01_硬件设计') / "_route_work.kicad_pcb"


def point(x, y):
    return pcbnew.VECTOR2I(round(x * MM), round(y * MM))


board = pcbnew.LoadBoard(str(BOARD_PATH))
front = board.GetLayerID("F.Cu")
back = board.GetLayerID("B.Cu")
inner_power = board.GetLayerID("In2.Cu")
nets = board.GetNetsByName()


def add_via(net_name, x, y, diameter=0.60, drill=0.30):
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(point(x, y))
    via.SetWidth(round(diameter * MM))
    via.SetDrill(round(drill * MM))
    via.SetLayerPair(front, back)
    via.SetNetCode(nets[net_name].GetNetCode())
    board.Add(via)
    return via


def add_track(net_name, x1, y1, x2, y2, width, layer=front):
    track = pcbnew.PCB_TRACK(board)
    track.SetStart(point(x1, y1))
    track.SetEnd(point(x2, y2))
    track.SetWidth(round(width * MM))
    track.SetLayer(layer)
    track.SetNetCode(nets[net_name].GetNetCode())
    board.Add(track)
    return track


def fanout(net_name, pad_xy, via_xy, width):
    add_track(net_name, pad_xy[0], pad_xy[1], via_xy[0], via_xy[1], width)
    add_via(net_name, via_xy[0], via_xy[1])


def add_rect_zone(net_name, layer, x1, y1, x2, y2, priority=1):
    polygon = pcbnew.SHAPE_POLY_SET()
    outline = polygon.NewOutline()
    for x, y in ((x1, y1), (x2, y1), (x2, y2), (x1, y2)):
        polygon.Append(round(x * MM), round(y * MM), outline)
    zone = pcbnew.ZONE(board)
    zone.SetLayer(layer)
    zone.SetNetCode(nets[net_name].GetNetCode())
    zone.SetAssignedPriority(priority)
    zone.SetLocalClearance(round(0.20 * MM))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    zone.SetThermalReliefGap(round(0.25 * MM))
    zone.SetThermalReliefSpokeWidth(round(0.30 * MM))
    zone.SetOutline(polygon)
    board.Add(zone)
    return zone


# Connect isolated GND track islands to the solid In1.Cu plane.
for x, y in (
    (107.1500, 95.9250),
    (123.8891, 71.0500),
    (135.1848, 83.3695),
    (137.2500, 93.4500),
    (139.0015, 109.5860),
    (144.2500, 91.0500),
    (155.0857, 85.3568),
    (162.4761, 104.5310),
    (173.6375, 100.4550),
):
    add_via("GND", x, y)

# Short, outward fanouts from otherwise-unrouted GND SMD pads.
for pad_xy, via_xy in (
    ((117.0250, 67.2500), (116.0000, 67.2500)),   # C9.2
    ((135.2000, 81.4500), (135.2000, 80.2500)),   # U6.49
    ((133.1500, 94.5000), (131.9500, 94.5000)),   # U6.74
    ((146.2000, 96.5500), (146.2000, 97.7500)),   # U6.99
    ((148.2500, 90.5000), (149.4500, 90.5000)),   # U6.10
    ((170.1500, 104.7500), (171.3500, 104.7500)), # U13.3
):
    fanout("GND", pad_xy, via_xy, 0.20)

# Local inner-layer power islands keep the MCU and USB power trunks wide.
add_rect_zone("+3.3V", inner_power, 131.0, 79.0, 150.5, 98.5)
add_rect_zone("+5V", inner_power, 168.0, 87.5, 179.0, 110.0)

# MCU +3.3 V fanouts into the local In2.Cu power island.
for pad_xy, via_xy in (
    ((145.7000, 81.4500), (145.7000, 80.2500)),
    ((134.7000, 81.4500), (134.7000, 80.2500)),
    ((148.2500, 90.0000), (149.4500, 90.0000)),
):
    fanout("+3.3V", pad_xy, via_xy, 0.50)

# Tie already-routed decoupling islands into the same +3.3 V plane.
for x, y in ((145.7500, 84.4000), (146.0000, 88.0000), (136.2000, 84.9500)):
    add_via("+3.3V", x, y)

# USB-C +5 V pad groups and the local bulk capacitor into the In2.Cu island.
for pad_xy, via_xy in (
    ((178.0000, 107.3000), (177.3500, 107.3000)),
    ((178.0000, 102.6000), (177.3500, 102.6000)),
    ((178.0000, 94.3000), (177.3500, 94.3000)),
    ((178.0000, 89.6000), (177.3500, 89.6000)),
    ((175.0675, 100.7500), (174.3500, 100.7500)),
):
    fanout("+5V", pad_xy, via_xy, 0.50)

# 0.15 mm (6 mil) is used only for dense fanout neck-downs produced by the router.
board.GetDesignSettings().m_TrackMinWidth = round(0.15 * MM)

pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(str(BOARD_PATH), board)
print("Added GND stitching, +3.3 V/+5 V power islands, and power fanouts")
