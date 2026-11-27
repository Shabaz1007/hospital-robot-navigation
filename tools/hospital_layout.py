"""Single source of truth for the hospital floor plan.

All units are metres. The building spans x = 0..30, y = 0..20 (world frame = map frame).
Edit this file and re-run  tools/generate_hospital.py  to regenerate BOTH the Gazebo
world (worlds/hospital.sdf) and the Nav2 map (maps/hospital_map.pgm/.yaml) so they
always agree.
"""

BUILDING = dict(x0=0.0, y0=0.0, x1=30.0, y1=20.0)
WALL_T = 0.20          # wall thickness
WALL_H = 2.50          # wall height
CORRIDOR = (8.5, 11.5) # corridor south / north wall y

# ---------------------------------------------------------------- walls ----
# Each wall: (name, x0, y0, x1, y1, [door gaps as (start, end) along the wall])
WALLS = [
    # outer shell
    ("wall_south", 0.0, 0.0, 30.0, 0.0, []),
    ("wall_north", 0.0, 20.0, 30.0, 20.0, []),
    ("wall_west", 0.0, 0.0, 0.0, 20.0, []),
    ("wall_east", 30.0, 0.0, 30.0, 20.0, []),
    # corridor walls with doorways (1.8 m doors, 5 m open lobby at reception)
    ("corridor_south", 0.0, 8.5, 30.0, 8.5,
     [(2.0, 7.0), (11.6, 13.4), (18.6, 20.4), (25.6, 27.4)]),
    ("corridor_north", 0.0, 11.5, 30.0, 11.5,
     [(3.1, 4.9), (10.6, 12.4), (17.6, 19.4), (25.1, 26.9)]),
    # south room partitions
    ("part_reception_pharmacy", 9.0, 0.0, 9.0, 8.5, []),
    ("part_pharmacy_lab", 16.0, 0.0, 16.0, 8.5, []),
    ("part_lab_store", 23.0, 0.0, 23.0, 8.5, []),
    # north room partitions
    ("part_wardA_wardB", 8.0, 11.5, 8.0, 20.0, []),
    ("part_wardB_icu", 15.0, 11.5, 15.0, 20.0, []),
    ("part_icu_or", 22.0, 11.5, 22.0, 20.0, []),
]

# ---------------------------------------------------------------- rooms ----
# Used for coloured floor tiles, labels and navigation goals.
# name: (x0, y0, x1, y1, rgb floor colour, goal (x, y, yaw))
ROOMS = {
    "reception":      (0.0, 0.0, 9.0, 8.5,   (0.86, 0.82, 0.70), (2.5, 3.5, 0.0)),
    "pharmacy":       (9.0, 0.0, 16.0, 8.5,  (0.74, 0.86, 0.74), (13.0, 3.0, -1.57)),
    "laboratory":     (16.0, 0.0, 23.0, 8.5, (0.74, 0.80, 0.90), (19.5, 6.6, -1.57)),
    "store":          (23.0, 0.0, 30.0, 8.5, (0.82, 0.78, 0.72), (26.2, 6.5, -1.57)),
    "corridor":       (0.0, 8.5, 30.0, 11.5, (0.80, 0.80, 0.80), (15.0, 10.0, 0.0)),
    "ward_a":         (0.0, 11.5, 8.0, 20.0, (0.90, 0.80, 0.80), (5.5, 15.8, 1.57)),
    "ward_b":         (8.0, 11.5, 15.0, 20.0,(0.90, 0.85, 0.75), (11.5, 15.0, 1.57)),
    "icu":            (15.0, 11.5, 22.0, 20.0,(0.95, 0.75, 0.75), (18.5, 15.5, 1.57)),
    "operating_room": (22.0, 11.5, 30.0, 20.0,(0.72, 0.88, 0.88), (26.0, 14.3, 1.57)),
}

ROBOT_SPAWN = ROOMS["reception"][5]

# ------------------------------------------------------ static furniture ----
# Mapped furniture (appears in BOTH Gazebo and the Nav2 map).
# ("box", name, cx, cy, sx, sy, height, rgb)   or
# ("cyl", name, cx, cy, radius, height, rgb)
WOOD = (0.55, 0.40, 0.25)
WHITE = (0.92, 0.92, 0.92)
STEEL = (0.60, 0.63, 0.66)
BLUE = (0.25, 0.45, 0.75)
GREEN = (0.20, 0.55, 0.30)

FURNITURE = [
    # Reception / lobby
    ("box", "reception_desk", 2.0, 6.5, 3.0, 0.8, 1.10, WOOD),
    ("box", "waiting_bench_1", 6.5, 2.0, 3.0, 0.5, 0.45, BLUE),
    ("box", "waiting_bench_2", 6.5, 4.0, 3.0, 0.5, 0.45, BLUE),
    ("cyl", "plant_1", 8.4, 0.6, 0.3, 1.2, GREEN),
    ("cyl", "plant_2", 0.6, 0.6, 0.3, 1.2, GREEN),
    # Pharmacy
    ("box", "pharmacy_shelf_south", 12.5, 0.45, 6.0, 0.5, 2.0, WHITE),
    ("box", "pharmacy_shelf_east", 15.6, 4.0, 0.5, 4.0, 2.0, WHITE),
    ("box", "pharmacy_counter", 11.0, 5.5, 2.5, 0.7, 1.0, WOOD),
    # Laboratory
    ("box", "lab_bench_south", 19.5, 0.5, 6.0, 0.8, 0.9, WHITE),
    ("box", "lab_island", 19.5, 4.0, 3.0, 1.2, 0.9, WHITE),
    ("box", "lab_fume_hood", 22.6, 6.5, 0.6, 1.5, 2.0, STEEL),
    # Store
    ("box", "store_rack_1", 25.0, 3.0, 0.6, 4.0, 2.2, STEEL),
    ("box", "store_rack_2", 27.5, 3.0, 0.6, 4.0, 2.2, STEEL),
    ("box", "store_rack_east", 29.6, 6.0, 0.6, 3.0, 2.0, STEEL),
    # Ward A (3 beds + bedside cabinets)
    ("box", "wardA_bed_1", 1.2, 18.85, 1.0, 2.1, 0.6, WHITE),
    ("box", "wardA_bed_2", 3.6, 18.85, 1.0, 2.1, 0.6, WHITE),
    ("box", "wardA_bed_3", 6.0, 18.85, 1.0, 2.1, 0.6, WHITE),
    ("box", "wardA_cabinet_1", 2.4, 19.6, 0.5, 0.5, 0.8, WOOD),
    ("box", "wardA_cabinet_2", 4.8, 19.6, 0.5, 0.5, 0.8, WOOD),
    # Ward B
    ("box", "wardB_bed_1", 9.5, 18.85, 1.0, 2.1, 0.6, WHITE),
    ("box", "wardB_bed_2", 11.5, 18.85, 1.0, 2.1, 0.6, WHITE),
    ("box", "wardB_bed_3", 13.5, 18.85, 1.0, 2.1, 0.6, WHITE),
    # ICU
    ("box", "icu_bed_1", 17.0, 18.6, 1.1, 2.2, 0.7, WHITE),
    ("box", "icu_bed_2", 20.0, 18.6, 1.1, 2.2, 0.7, WHITE),
    ("box", "icu_monitor_cart_1", 18.3, 19.4, 0.6, 0.6, 1.5, STEEL),
    ("box", "icu_monitor_cart_2", 21.4, 19.4, 0.6, 0.6, 1.5, STEEL),
    # Operating room
    ("box", "or_table", 26.0, 16.5, 2.0, 0.8, 0.9, STEEL),
    ("box", "or_cabinets", 29.6, 16.0, 0.6, 3.0, 2.0, WHITE),
    ("box", "or_anesthesia_cart", 24.0, 17.5, 0.6, 0.6, 1.2, BLUE),
]

# -------------------------------------------- unmapped obstacles (test) ----
# These exist ONLY in Gazebo, not in the map, so the robot must detect and avoid them.
ORANGE = (0.95, 0.55, 0.10)
YELLOW = (0.95, 0.85, 0.10)
UNMAPPED_OBSTACLES = [
    ("box", "medicine_trolley", 10.5, 9.4, 0.9, 0.5, 1.0, ORANGE),   # low: depth camera
    ("box", "wheelchair", 21.5, 9.05, 0.7, 0.65, 0.9, YELLOW),        # low: depth camera
    ("box", "stretcher", 2.0, 14.5, 2.0, 0.7, 0.8, ORANGE),           # inside Ward A (clear of the door)
    ("cyl", "iv_stand", 18.0, 13.0, 0.25, 1.8, STEEL),                # tall: LiDAR
    ("cyl", "standing_visitor", 7.5, 9.6, 0.25, 1.7, BLUE),           # tall: LiDAR
]

# Moving visitors (tall cylinders, driven by scripts/moving_visitor.py).
# name: (x, y, axis, travel distance, speed)
MOVING_VISITORS = {
    "visitor_1": (14.0, 9.0, "y", 2.0, 0.35),    # crosses the corridor
    "visitor_2": (17.0, 10.9, "x", 8.0, 0.45),   # walks along the corridor
}
VISITOR_RADIUS = 0.25
VISITOR_HEIGHT = 1.70


# ------------------------------------------------- centre on the origin ----
# Everything above is drawn with the building's bottom-left corner at (0, 0).
# Shift it so the building is CENTRED on the world/map origin (x -15..15, y -10..10):
# the Gazebo and RViz grids then sit under the hospital.
OFFSET_X, OFFSET_Y = -15.0, -10.0


def _shift():
    global BUILDING, WALLS, ROOMS, FURNITURE, UNMAPPED_OBSTACLES, MOVING_VISITORS, ROBOT_SPAWN, CORRIDOR
    dx, dy = OFFSET_X, OFFSET_Y
    BUILDING = dict(x0=BUILDING["x0"] + dx, y0=BUILDING["y0"] + dy,
                    x1=BUILDING["x1"] + dx, y1=BUILDING["y1"] + dy)
    CORRIDOR = (CORRIDOR[0] + dy, CORRIDOR[1] + dy)
    new_walls = []
    for n, x0, y0, x1, y1, gaps in WALLS:
        off = dx if abs(y1 - y0) < 1e-9 else dy          # gaps run along the wall
        new_walls.append((n, x0 + dx, y0 + dy, x1 + dx, y1 + dy,
                          [(g0 + off, g1 + off) for g0, g1 in gaps]))
    WALLS = new_walls
    ROOMS = {k: (x0 + dx, y0 + dy, x1 + dx, y1 + dy, c, (g[0] + dx, g[1] + dy, g[2]))
             for k, (x0, y0, x1, y1, c, g) in ROOMS.items()}

    def items(lst):
        return [(it[0], it[1], it[2] + dx, it[3] + dy) + tuple(it[4:]) for it in lst]
    FURNITURE = items(FURNITURE)
    UNMAPPED_OBSTACLES = items(UNMAPPED_OBSTACLES)
    MOVING_VISITORS = {k: (x + dx, y + dy, a, d, s) for k, (x, y, a, d, s) in MOVING_VISITORS.items()}
    ROBOT_SPAWN = ROOMS["reception"][5]


_shift()
