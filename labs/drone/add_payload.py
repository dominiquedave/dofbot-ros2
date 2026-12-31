"""Copy the drone models to OUT with a KG payload bolted on top of the X3 (used by ./sim.sh drone KG).

    python3 add_payload.py 0.2 /tmp/drone_models
A negative KG strips that much off the airframe instead (inertia left as is).
The payload is a real link (weight and inertia) with a fixed joint and no collision shape.
"""
import os
import shutil
import sys

kg, out = float(sys.argv[1]), sys.argv[2]
assert -0.5 < kg < 0.6 and kg, "payload must be -0.5 to 0.6 kg, not 0 (the rotors lift about 2.2 kg in total)"
src = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models")
shutil.copytree(src, out, dirs_exist_ok=True)
path = os.path.join(out, "x3_uav", "model.sdf")
side = 0.08
i = kg * side ** 2 / 6
link = f"""
        <link name="X3/payload">
            <pose>0 0 0.09 0 0 0</pose>
            <inertial><mass>{kg}</mass><inertia><ixx>{i}</ixx><iyy>{i}</iyy><izz>{i}</izz>
                <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
            <visual name="cell"><geometry><box><size>{side} {side} {side}</size></box></geometry>
                <material><ambient>0 0.8 0.5 1</ambient><diffuse>0 0.8 0.5 1</diffuse>
                <emissive>0 0.5 0.3 1</emissive></material></visual>
        </link>
        <joint name="X3/payload_joint" type="fixed">
            <parent>X3/base_link</parent><child>X3/payload</child>
        </joint>
"""
s = open(path).read()
if kg < 0:
    assert s.count("<mass>1.5</mass>") == 1, "base mass not found"
    open(path, "w").write(s.replace("<mass>1.5</mass>", f"<mass>{1.5 + kg}</mass>"))
    print(f"{-kg} kg stripped off the airframe")
    sys.exit()
head, sep, tail = s.rpartition("</model>")
assert sep, "no </model> in model.sdf"
open(path, "w").write(head + link + sep + tail)
print(f"payload {kg} kg bolted on")
