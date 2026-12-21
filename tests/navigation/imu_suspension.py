"""Compare the production suspension to the original rigid-axle IMU control."""
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET


def rigid_reference(xml):
    # Only the copy in the test build directory loses its vertical slides.
    scene = ET.parse(xml)
    remove = []
    offset = 0
    for body in scene.iterfind(".//worldbody//body"):
        for joint in list(body):
            if joint.tag not in ("freejoint", "joint"):
                continue
            kind = joint.get("type", joint.tag)
            if joint.get("class") == "wheel_suspension":
                remove.append(offset)
                body.remove(joint)
            offset += {"freejoint": 7, "free": 7, "ball": 4}.get(kind, 1)
    if len(remove) != 4:
        raise ValueError("expected four suspension slides")
    for key in scene.iterfind("keyframe/key"):
        q = key.attrib["qpos"].split()
        if len(q) != offset:
            raise ValueError("unexpected keyframe layout")
        key.set("qpos", " ".join(v for i, v in enumerate(q) if i not in remove))
    path = xml.with_name(xml.stem + "-rigid.xml")
    scene.write(path)
    return path


if __name__ == "__main__":
    probe, *args = sys.argv[1:]
    subprocess.run([probe, *args], check=True)
    # Run each session in a fresh process to isolate the firmware runtime.
    rigid = rigid_reference(Path(args[args.index("--xml") + 1]))
    subprocess.run([probe, "--assets", args[args.index("--assets") + 1],
                    "--config", args[args.index("--config") + 1],
                    "--xml", rigid, "--no-lidar", "--headless"], check=True)
