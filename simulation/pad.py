"""Build a static visual pad from 36h11 ID 0. No collision surface above the ground."""

import argparse
import xml.etree.ElementTree as ET

# One white cell around the 8x8 marker gives a 40 cm square pad.
CELLS = (
    "00000000",
    "00010000",
    "00110100",
    "00001010",
    "00001100",
    "01011100",
    "01010110",
    "00000000",
)
CELL_M = 0.04


def make_pad(east=0.6, north=-0.3):
    sdf = ET.Element("sdf", version="1.9")
    model = ET.SubElement(sdf, "model", name="padlock_tag")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{east} {north} 0 0 0 0"
    link = ET.SubElement(model, "link", name="pad")

    def tile(name, x, y, z, size, color):
        visual = ET.SubElement(link, "visual", name=name)
        ET.SubElement(visual, "pose").text = f"{x:.4f} {y:.4f} {z} 0 0 0"
        ET.SubElement(visual, "cast_shadows").text = "false"
        box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
        ET.SubElement(box, "size").text = f"{size} {size} 0.001"
        material = ET.SubElement(visual, "material")
        for field in ("ambient", "diffuse", "emissive"):
            ET.SubElement(material, field).text = f"{color} {color} {color} 1"

    tile("background", 0, 0, 0.001, 10 * CELL_M, 1)
    for row, line in enumerate(CELLS):
        for col, value in enumerate(line):
            if value == "0":
                tile(
                    f"cell_{row}_{col}",
                    (col - 3.5) * CELL_M,
                    (3.5 - row) * CELL_M,
                    0.002,
                    CELL_M,
                    0,
                )
    return ET.tostring(sdf, encoding="unicode")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--east", type=float, default=0.6)
    parser.add_argument("--north", type=float, default=-0.3)
    print(make_pad(**vars(parser.parse_args())))
