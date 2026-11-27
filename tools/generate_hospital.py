#!/usr/bin/env python3
"""Generate the hospital Gazebo world and the matching Nav2 occupancy map.

Usage (from the package root):
    python3 tools/generate_hospital.py
Outputs:
    worlds/hospital.sdf            Gazebo Harmonic world
    maps/hospital_map.pgm/.yaml    Nav2 map (walls + mapped furniture only)
    docs/hospital_floor_plan.png   labelled floor plan (needs matplotlib, optional)
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import hospital_layout as L  # noqa: E402

MAP_RES = 0.05
MAP_PAD = 1.0  # metres of unknown space around the building


# ------------------------------------------------------------------ helpers --
def wall_segments():
    """Split every wall into solid boxes around its door gaps.
    Returns list of (name, cx, cy, sx, sy)."""
    out = []
    t = L.WALL_T
    for name, x0, y0, x1, y1, gaps in L.WALLS:
        horizontal = abs(y1 - y0) < 1e-9
        a0, a1 = (x0, x1) if horizontal else (y0, y1)
        # extend by half thickness so corners close
        a0 -= t / 2
        a1 += t / 2
        cuts = sorted(gaps)
        pieces, start = [], a0
        for g0, g1 in cuts:
            if g0 > start:
                pieces.append((start, g0))
            start = g1
        if a1 > start:
            pieces.append((start, a1))
        for i, (p0, p1) in enumerate(pieces):
            length = p1 - p0
            if length < 1e-3:
                continue
            mid = (p0 + p1) / 2
            if horizontal:
                out.append((f"{name}_{i}", mid, y0, length, t))
            else:
                out.append((f"{name}_{i}", x0, mid, t, length))
    return out


def rgba(c, a=1.0):
    return f"{c[0]:.2f} {c[1]:.2f} {c[2]:.2f} {a:.2f}"


def material(c):
    return (f"<material><ambient>{rgba(c)}</ambient><diffuse>{rgba(c)}</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def box_link(name, sx, sy, sz, color, collide=True):
    geom = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
    col = f"<collision name='collision'>{geom}</collision>" if collide else ""
    return (f"<link name='{name}_link'>{col}"
            f"<visual name='visual'>{geom}{material(color)}</visual></link>")


def cyl_link(name, r, h, color):
    geom = f"<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>"
    return (f"<link name='{name}_link'><collision name='collision'>{geom}</collision>"
            f"<visual name='visual'>{geom}{material(color)}</visual></link>")


def static_model(name, x, y, z, link_xml):
    return (f"\n    <model name='{name}'><static>true</static>"
            f"<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>{link_xml}</model>")


def item_model(item):
    if item[0] == "box":
        _, name, cx, cy, sx, sy, h, col = item
        return static_model(name, cx, cy, h / 2, box_link(name, sx, sy, h, col))
    _, name, cx, cy, r, h, col = item
    return static_model(name, cx, cy, h / 2, cyl_link(name, r, h, col))


def visitor_model(name, x, y):
    r, h = L.VISITOR_RADIUS, L.VISITOR_HEIGHT
    geom = f"<geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>"
    head = (f"<visual name='head'><pose>0 0 {h/2 + 0.12:.2f} 0 0 0</pose>"
            f"<geometry><sphere><radius>0.12</radius></sphere></geometry>"
            f"{material((0.90, 0.75, 0.60))}</visual>")
    # gravity off + VelocityControl: the cylinder glides upright like a walking person
    return f"""
    <model name='{name}'>
      <pose>{x:.2f} {y:.2f} {h/2 + 0.01:.3f} 0 0 0</pose>
      <link name='body'>
        <gravity>false</gravity>
        <inertial><mass>500</mass><inertia><ixx>100000</ixx><iyy>100000</iyy><izz>100000</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <!-- no <collision>: visitors are seen by the LiDAR (it renders visuals) but can never
             be pushed over by, or push, the robot -->
        <visual name='visual'>{geom}{material((0.20, 0.35, 0.65))}</visual>
        {head}
      </link>
      <plugin filename='gz-sim-velocity-control-system' name='gz::sim::systems::VelocityControl'/>
      <plugin filename='gz-sim-odometry-publisher-system' name='gz::sim::systems::OdometryPublisher'>
        <odom_frame>{name}_odom</odom_frame>
        <robot_base_frame>{name}</robot_base_frame>
        <odom_publish_frequency>10</odom_publish_frequency>
      </plugin>
    </model>"""


# -------------------------------------------------------------------- world --
def build_world(lidar_visible=False):
    parts = []
    # coloured floor tiles (visual only, 5 mm high, no collision)
    for rname, (x0, y0, x1, y1, col, _) in L.ROOMS.items():
        parts.append(static_model(
            f"floor_{rname}", (x0 + x1) / 2, (y0 + y1) / 2, 0.0025,
            box_link(f"floor_{rname}", x1 - x0, y1 - y0, 0.005, col, collide=False)))
    # walls in one static model
    wall_links = []
    for name, cx, cy, sx, sy in wall_segments():
        wall_links.append(
            f"<link name='{name}'><pose>{cx:.3f} {cy:.3f} {L.WALL_H/2:.3f} 0 0 0</pose>"
            f"<collision name='c'><geometry><box><size>{sx:.3f} {sy:.3f} {L.WALL_H}</size></box></geometry></collision>"
            f"<visual name='v'><geometry><box><size>{sx:.3f} {sy:.3f} {L.WALL_H}</size></box></geometry>"
            f"{material((0.93, 0.93, 0.88))}</visual></link>")
    parts.append("\n    <model name='hospital_walls'><static>true</static>" + "".join(wall_links) + "</model>")
    parts.append("\n    <!-- ===== mapped furniture ===== -->")
    parts += [item_model(i) for i in L.FURNITURE]
    parts.append("\n    <!-- ===== UNMAPPED obstacles: not in the Nav2 map ===== -->")
    obstacles = L.UNMAPPED_OBSTACLES
    if lidar_visible:   # raise low obstacles above the 1.21 m LiDAR plane
        obstacles = [it[:6] + (max(it[6], 1.4),) + it[7:] if it[0] == "box"
                     else it[:5] + (max(it[5], 1.4),) + it[6:] for it in obstacles]
    parts += [item_model(i) for i in obstacles]
    parts.append("\n    <!-- ===== moving visitors (scripts/moving_visitor.py) ===== -->")
    for vname, (x, y, *_rest) in L.MOVING_VISITORS.items():
        parts.append(visitor_model(vname, x, y))

    return f"""<?xml version="1.0" ?>
<!-- AUTO-GENERATED by tools/generate_hospital.py from tools/hospital_layout.py. Edit the layout, not this file. -->
<sdf version="1.9">
  <world name="hospital">
    <physics name="2ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <!-- render engine comes from the launch file (render_engine:=ogre2|ogre) -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.85 0.95 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>15 10 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 50</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 50</size></plane></geometry>
          {material((0.55, 0.55, 0.55))}
        </visual>
      </link>
    </model>
{''.join(parts)}
  </world>
</sdf>
"""


# ---------------------------------------------------------------------- map --
def build_map():
    import numpy as np
    b = L.BUILDING
    ox, oy = b["x0"] - MAP_PAD, b["y0"] - MAP_PAD
    w = int(round((b["x1"] - b["x0"] + 2 * MAP_PAD) / MAP_RES))
    h = int(round((b["y1"] - b["y0"] + 2 * MAP_PAD) / MAP_RES))
    UNKNOWN, FREE, OCC = 205, 254, 0
    img = np.full((h, w), UNKNOWN, dtype=np.uint8)

    def to_px(x, y):
        return (x - ox) / MAP_RES, (y - oy) / MAP_RES

    def fill_rect(x0, y0, x1, y1, val):
        c0, r0 = to_px(x0, y0)
        c1, r1 = to_px(x1, y1)
        c0, c1 = int(math.floor(c0)), int(math.ceil(c1))
        r0, r1 = int(math.floor(r0)), int(math.ceil(r1))
        img[max(0, r0):min(h, r1), max(0, c0):min(w, c1)] = val

    def fill_circle(cx, cy, r, val):
        yy, xx = np.mgrid[0:h, 0:w]
        px = ox + (xx + 0.5) * MAP_RES
        py = oy + (yy + 0.5) * MAP_RES
        img[(px - cx) ** 2 + (py - cy) ** 2 <= r * r] = val

    fill_rect(b["x0"], b["y0"], b["x1"], b["y1"], FREE)
    for _, cx, cy, sx, sy in wall_segments():
        fill_rect(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2, OCC)
    for it in L.FURNITURE:
        if it[0] == "box":
            _, _, cx, cy, sx, sy, _, _ = it
            fill_rect(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2, OCC)
        else:
            _, _, cx, cy, r, _, _ = it
            fill_circle(cx, cy, r, OCC)
    img = np.flipud(img)  # PGM row 0 is the top (max y)

    os.makedirs(os.path.join(ROOT, "maps"), exist_ok=True)
    with open(os.path.join(ROOT, "maps", "hospital_map.pgm"), "wb") as f:
        f.write(f"P5\n# hospital map, {MAP_RES} m/px\n{w} {h}\n255\n".encode())
        f.write(img.tobytes())
    with open(os.path.join(ROOT, "maps", "hospital_map.yaml"), "w") as f:
        f.write(f"image: hospital_map.pgm\nmode: trinary\nresolution: {MAP_RES}\n"
                f"origin: [{ox:.2f}, {oy:.2f}, 0.0]\nnegate: 0\n"
                f"occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return img


def build_plan_png():
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle, Circle
    except ImportError:
        print("matplotlib not found: skipping floor plan PNG")
        return
    fig, ax = plt.subplots(figsize=(15, 10.5))
    for rname, (x0, y0, x1, y1, col, goal) in L.ROOMS.items():
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=col, zorder=0))
        label = "ICU" if rname == "icu" else rname.replace("_", " ").title()
        ly = L.CORRIDOR[1] - 0.6 if rname == "corridor" else (y0 + 0.8 if y0 >= L.CORRIDOR[1] - 1e-6 else y1 - 0.8)
        ax.text((x0 + x1) / 2, ly, label,
                ha="center", va="center", fontsize=12, weight="bold", zorder=5)
        ax.plot(goal[0], goal[1], marker="*", color="crimson", ms=14, zorder=6)
    for _, cx, cy, sx, sy in wall_segments():
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, color="black", zorder=3))

    def draw(it, face, hatch=None, alpha=1.0):
        if it[0] == "box":
            _, n, cx, cy, sx, sy, hgt, _ = it
            ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, facecolor=face,
                                   edgecolor="k", lw=0.6, hatch=hatch, alpha=alpha, zorder=4))
        else:
            _, n, cx, cy, r, hgt, _ = it
            ax.add_patch(Circle((cx, cy), r, facecolor=face, edgecolor="k", lw=0.6,
                                hatch=hatch, alpha=alpha, zorder=4))

    for it in L.FURNITURE:
        draw(it, "#8a8f96")
    for it in L.UNMAPPED_OBSTACLES:
        draw(it, "#f39c12", hatch="//")
    for n, (x, y, axis, d, _) in L.MOVING_VISITORS.items():
        ax.add_patch(Circle((x, y), L.VISITOR_RADIUS, color="#2e6fd8", zorder=4))
        dx, dy = (d, 0) if axis == "x" else (0, d)
        ax.annotate("", xy=(x + dx, y + dy), xytext=(x, y),
                    arrowprops=dict(arrowstyle="<->", color="#2e6fd8", lw=2), zorder=4)
    sx, sy, _ = L.ROBOT_SPAWN
    ax.add_patch(Rectangle((sx - 0.31, sy - 0.30), 0.61, 0.60, color="#16a085", zorder=7))
    ax.text(sx, sy - 0.75, "robot start", ha="center", fontsize=9, color="#16a085", zorder=7)

    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    ax.legend(handles=[
        Patch(color="black", label="Walls (mapped)"),
        Patch(facecolor="#8a8f96", edgecolor="k", label="Furniture (mapped)"),
        Patch(facecolor="#f39c12", edgecolor="k", hatch="//", label="Unmapped obstacles (Gazebo only)"),
        Patch(color="#2e6fd8", label="Moving visitors"),
        Line2D([], [], marker="*", color="crimson", ls="", ms=12, label="Navigation goals"),
    ], loc="upper center", bbox_to_anchor=(0.5, -0.06), ncol=5, fontsize=10, frameon=False)
    b = L.BUILDING
    ax.set_xlim(b["x0"] - 0.5, b["x1"] + 0.5)
    ax.set_ylim(b["y0"] - 0.5, b["y1"] + 0.5)
    ax.set_aspect("equal")
    ax.set_xticks(range(int(b["x0"]), int(b["x1"]) + 1, 2))
    ax.set_yticks(range(int(b["y0"]), int(b["y1"]) + 1, 2))
    ax.grid(alpha=0.25)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Hospital floor plan for autonomous navigation (30 m × 20 m)", fontsize=14)
    os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
    fig.savefig(os.path.join(ROOT, "docs", "hospital_floor_plan.png"), dpi=130, bbox_inches="tight")


if __name__ == "__main__":
    os.makedirs(os.path.join(ROOT, "worlds"), exist_ok=True)
    with open(os.path.join(ROOT, "worlds", "hospital.sdf"), "w") as f:
        f.write(build_world())
    with open(os.path.join(ROOT, "worlds", "hospital_lidar.sdf"), "w") as f:
        f.write(build_world(lidar_visible=True))
    build_map()
    build_plan_png()
    print("Generated worlds/hospital.sdf, maps/hospital_map.{pgm,yaml}, docs/hospital_floor_plan.png")
