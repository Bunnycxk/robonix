"""Prepare the patched DeepRobotics MJCF for both the bridge and Web3D."""

from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET


def main():
    sim = Path(__file__).resolve().parent
    robot = sim / ".cache/web3d/assets/robots/lite3"
    model = ET.parse(sys.argv[1])
    world = model.find("worldbody")
    # The environment already supplies the ground plane and lighting.
    world.remove(world.find("geom[@name='floor']"))
    for light in world.findall("light"):
        world.remove(light)

    # The scene compiler resolves mesh files relative to its meshes directory.
    for mesh in model.findall("asset/mesh"):
        mesh.set("file", Path(mesh.attrib["file"]).name)
    urdf = sim.parents[1] / "urdf"
    shutil.copytree(urdf / "meshes", robot / "meshes", dirs_exist_ok=True)
    shutil.copyfile(urdf / "LICENSE.txt", robot / "LICENSE.txt")
    model.write(robot / "Lite3.xml", encoding="utf-8")


if __name__ == "__main__":
    main()
