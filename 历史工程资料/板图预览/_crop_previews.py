from pathlib import Path
import re


JOBS = [
    ("_preview_top_full.svg", "_preview_mcu_top.svg", (43.0, 18.0, 25.0, 25.0)),
    ("_preview_bottom_full.svg", "_preview_mcu_bottom.svg", (32.0, 18.0, 25.0, 25.0)),
    ("_preview_top_full.svg", "_preview_usb_top.svg", (80.5, 26.0, 19.0, 28.0)),
    ("_preview_bottom_full.svg", "_preview_usb_bottom.svg", (0.5, 26.0, 19.0, 28.0)),
]


for source, destination, (x, y, width, height) in JOBS:
    svg = Path(source).read_text(encoding="utf-8")
    pixel_height = 1200
    pixel_width = round(pixel_height * width / height)
    replacement = (
        f'width="{pixel_width}px" height="{pixel_height}px" '
        f'viewBox="{x:.4f} {y:.4f} {width:.4f} {height:.4f}"'
    )
    svg = re.sub(
        r'width="[^"]+" height="[^"]+" viewBox="[^"]+"',
        replacement,
        svg,
        count=1,
    )
    Path(destination).write_text(svg, encoding="utf-8")
    print(destination)
