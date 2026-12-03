import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ROW_Y, CAR_W, CAR_L, GAP, L, KERB = 11.644, 2.12, 2.9987, 0.75, 26.346, 13.763
MOUTH = ROW_Y - CAR_L/2
COLOURS = [".63 .68 .72", ".08 .25 .52", ".86 .88 .86", ".17 .38 .29", ".62 .12 .10", ".75 .53 .15"]


def f(v):
    return f"{v:.4f}".rstrip("0").rstrip(".") if isinstance(v, float) else str(v)


def box(name, pose, size, colour, collide=True):
    p, s = " ".join(map(f, pose)), " ".join(map(f, size))
    geometry = f"<geometry><box><size>{s}</size></box></geometry>"
    out = [f'        <visual name="{name}"><pose>{p}</pose>{geometry}'
           f'<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material></visual>']
    if collide:
        out.append(f'        <collision name="{name}_collision"><pose>{p}</pose>{geometry}</collision>')
    return out


def model(name, parts, pose=(0, 0, 0, 0, 0, 0)):
    return ([f'    <model name="{name}">', "      <static>true</static>",
             f"      <pose>{' '.join(map(f, pose))}</pose>", '      <link name="body">']
            + parts + ["      </link>", "    </model>"])


def prop(name, x, y, sx, sy, h, colour):
    return model(name, box("body", (0, 0, h/2, 0, 0, 0), (sx, sy, h), colour), (x, y, 0, 0, 0, 0))


def car(name, x, y, yaw, colour):
    return [f"    <include><uri>model://models/car</uri><name>{name}</name>"
            f"<pose>{f(x)} {f(y)} 0 0 0 {f(yaw)}</pose>",
            '      <experimental:params><visual element_id="body::paint" action="modify">'
            f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material>"
            "</visual></experimental:params></include>"]


def person(name, x, y, axis, reference, stiffness):
    shirt, trousers = ".15 .45 .25", ".15 .17 .25"
    yaw = 0.0 if axis == "x" else math.pi/2
    body = (box("left_leg", (0, 0.1, 0.425, 0, 0, 0), (0.14, 0.14, 0.85), trousers, False)
            + box("right_leg", (0, -0.1, 0.425, 0, 0, 0), (0.14, 0.14, 0.85), trousers, False)
            + box("torso", (0, 0, 1.15, 0, 0, 0), (0.26, 0.44, 0.6), shirt, False)
            + box("left_arm", (0, 0.28, 1.12, 0, 0, 0), (0.1, 0.1, 0.6), shirt, False)
            + box("right_arm", (0, -0.28, 1.12, 0, 0, 0), (0.1, 0.1, 0.6), shirt, False)
            + ['        <visual name="head"><pose>0 0 1.6 0 0 0</pose><geometry><sphere><radius>0.12</radius>'
               '</sphere></geometry><material><ambient>.85 .68 .55 1</ambient><diffuse>.85 .68 .55 1</diffuse>'
               '</material></visual>', '        <inertial><mass>70</mass></inertial>'])
    lines = model(name, body, (x, y, 0, 0, 0, yaw))
    lines[1] = "      <static>false</static>"
    lines[-1:-1] = ['      <joint name="walk" type="prismatic">', "        <parent>world</parent>",
                    "        <child>body</child>", "        <axis>", "          <xyz>1 0 0</xyz>",
                    f"          <dynamics><spring_reference>{f(float(reference))}</spring_reference>"
                    f"<spring_stiffness>{f(float(stiffness))}</spring_stiffness></dynamics>", "        </axis>", "      </joint>",
                    '      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
                    f"<odom_topic>/evaluation/{name}</odom_topic><odom_frame>world</odom_frame>"
                    "<odom_publish_frequency>10</odom_publish_frequency></plugin>"]
    return lines


def lay_row(row, specs, lines, count):
    sign = 1 if row == "north" else -1
    y, yaw = sign*ROW_Y, -sign*math.pi/2
    xs, cars, face = [], [], -L + 0.5
    for spec in specs + [None]:
        n = spec["cars_before"] if spec else int((L - 0.5 - face + GAP)//(CAR_W + GAP))
        for _ in range(n):
            cars.append([face + CAR_W/2, y, yaw])
            face += CAR_W + GAP
        if spec:
            xs.append(face - GAP + spec["width"]/2)
            face += spec["width"] - GAP
    end = face - GAP + 0.3
    if L - 0.5 - end > 0.3:
        lines += prop(f"planter_{row}", (end + L - 0.5)/2, y, L - 0.5 - end, CAR_L, 0.8, "0.3 0.45 0.25")
    cases = []
    for k, spec in enumerate(specs):
        x, w, name = xs[k], spec["width"], spec["name"]
        neighbours = [min(cars, key=lambda c: abs(c[0] - (x + side*(w/2 + CAR_W/2)))) for side in (-1, 1)]
        for c, side, angle in zip(neighbours, (-1, 1), spec.get("angles", (0, 0))):
            c[2] += math.radians(angle)*side*(-sign)
        ahead = -1 if row == "north" else 1
        if spec.get("corner"):
            lines += prop(f"corner_{name}", x + ahead*(w/2 + CAR_W/2), sign*(MOUTH - spec["corner"]/2),
                          CAR_W, spec["corner"], 1.0, "0.8 0.5 0.1")
        if spec.get("bollard"):
            lines += prop(f"bollard_{name}", x, sign*(MOUTH - 0.2), 0.5, 0.4, 1.3, ".82 .59 .13")
        if spec.get("aisle_block"):
            lines += prop(f"aisle_block_{name}", x, sign*(MOUTH - 0.55), 1.2, 0.3, 0.3, ".55 .55 .5")
        if spec.get("bin"):
            lines += prop(f"bin_{name}", x - 0.2, y, 0.65, 0.65, 1.3, ".16 .29 .18")
        if spec.get("block"):
            lines += prop(f"block_{name}", x, sign*(ROW_Y + 0.3), 1.2, 0.6, 0.45, "0.45 0.45 0.48")
        if spec.get("back"):
            lines += prop(f"wall_box_{name}", x, sign*(KERB - spec["back"]/2), w - 0.2, spec["back"], 1.8, "0.55 0.55 0.6")
        cases.append({"name": name, "row": row, "x": round(x, 3), "mouth_y": round(sign*MOUTH, 3), "width_m": w,
                      "description": spec["description"], "valid": spec["valid"], "reason": spec["reason"],
                      "checks": spec["checks"], **({"angled": True} if spec.get("angles") else {})})
    for i, (cx, cy, cyaw) in enumerate(cars):
        lines += car(f"car_{row}_{i:02d}", cx, cy, cyaw, COLOURS[(count + i) % len(COLOURS)])
    return cases, count + len(cars)


def build(world):
    layout = json.loads((ROOT/f"evaluation/layouts/{world}.json").read_text())
    main = (ROOT/"models/parking_lot.sdf").read_text()
    lines = main[:main.index('    <model name="ground">')].rstrip("\n").split("\n")
    grass, asphalt = ".42 .49 .34", ".32 .34 .35"
    lines += model("ground", box("grass", (-3, 0, -0.26, 0, 0, 0), (74.692, 42.107, 0.4), grass, False)
                   + box("asphalt", (0, 0, -0.05, 0, 0, 0), (52.692, 28.107, 0.1), asphalt)
                   + box("entrance", (-30.546, -6.6467, -0.05, 0, 0, 0), (8.4, 5.6, 0.1), asphalt))
    walls, curbs = [], []
    for name, x, y, sx, sy in (("north", 0, 14.0534, 52.912, 0.22), ("south", 0, -14.0534, 52.912, 0.22),
                               ("east", 26.346, 0, 0.22, 28.107), ("west_upper", -26.346, 5.1034, 0.22, 17.9001),
                               ("west_lower", -26.346, -11.7501, 0.22, 4.6067)):
        walls += box(name, (x, y, 0.7, 0, 0, 0), (sx, sy, 1.4), ".65 .66 .61")
    for name, x, y, sx, sy in (("north", 0, 13.8534, 52.472, 0.18), ("south", 0, -13.8534, 52.472, 0.18),
                               ("east", 26.146, 0, 0.18, 27.887), ("west_upper", -26.146, 5.1034, 0.18, 17.9001),
                               ("west_lower", -26.146, -11.7501, 0.18, 4.6067),
                               ("entry_north", -30.546, -3.8467, 8.4, 0.18), ("entry_south", -30.546, -9.4467, 8.4, 0.18)):
        curbs += box(name, (x, y, 0.09, 0, 0, 0), (sx, sy, 0.18), ".73 .73 .68")
    lines += model("perimeter_walls", walls) + model("curbs", curbs)
    count = 0
    for i, side in enumerate((-1, 1)):
        for j, x in enumerate(np.arange(-18.0, 18.01, 2.4)):
            lines += car(f"car_inner_{'north' if side > 0 else 'south'}_{j:02d}", x, side*1.6494,
                         side*math.pi/2, COLOURS[(i*3 + j) % len(COLOURS)])
    cases = []
    for row in ("south", "north"):
        found, count = lay_row(row, layout[row], lines, count)
        cases += found
    named = {c["name"]: c for c in cases}
    for p in layout.get("people", []):
        x = named[p["bay"]]["x"] + p["dx"] if "bay" in p else p["x"]
        lines += person(p["name"], x, p["y"], p["axis"], p["reference"], p["stiffness"])
    (ROOT/f"models/{world}.sdf").write_text("\n".join(lines + ["  </world>", "</sdf>", ""]))
    reference = json.loads((ROOT/"evaluation/reference.json").read_text())
    reference["cases"] = sorted(cases, key=lambda c: (c["row"] == "north", c["name"]))
    reference["starts"], reference["people"] = layout["starts"], layout.get("people", [])
    name = "reference.json" if world == "parking_lot" else f"reference_{world}.json"
    (ROOT/"evaluation"/name).write_text(json.dumps(reference, indent=2) + "\n")
    return cases


if __name__ == "__main__":
    for case in build(sys.argv[1] if len(sys.argv) > 1 else "parking_lot"):
        print(case["name"], case["x"], case["width_m"], case["description"])
