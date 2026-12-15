"""
Cat feeder - rotating pocket disc with integrated roller thrust bearing.
Generates: bottom_plate.stl, rotating_disc.stl, roller.stl, rollers_set.stl
All dimensions in mm. Edit the parameters below and re-run to adjust.
"""
import math
import numpy as np
import trimesh
from manifold3d import Manifold, set_circular_segments

set_circular_segments(128)

# ---------------- Parameters ----------------
# Bearing (cylindrical rollers, axis radial)
ROLLER_D = 6.0          # roller diameter
ROLLER_L = 6.0          # roller length
ROLLER_CHAMFER = 0.4
RACE_R = 62.0           # radius of the roller track (centre line)
RACE_W = 6.8            # groove radial width (roller length + clearance)
FACE_GAP = 0.8          # gap between plate top and disc underside
RACE_DEPTH = (ROLLER_D - FACE_GAP) / 2  # groove depth in each part (2.6)

# Bottom plate
PLATE_R = 80.0
PLATE_T = 6.0
MOUNT_HOLE_R = 76.0     # 4 mounting holes for the rest of the feeder
MOUNT_HOLE_D = 4.0      # for M3 heat-set inserts (standard M3 x 5.7 mm insert)

# SG90 servo (mounted from below, tabs screwed under the plate)
SERVO_BODY_L = 23.2     # 22.5-22.8 body + clearance
SERVO_BODY_W = 12.8     # 12.2 body + clearance
SERVO_SHAFT_OFFSET = 5.4  # shaft centre -> body centre along length
SERVO_HOLE_SPACING = 27.5
SERVO_SCREW_D = 1.7     # M2 bolt cuts its own thread in the plastic
                        # (an M2 insert would leave only ~0.5 mm wall to the servo opening)
SERVO_SCREW_DEPTH = 6.0  # = plate thickness -> goes all the way through

# Kibble pocket / exit hole
POCKET_R = 38.0         # radius where pocket & exit hole sit
POCKET_D = 24.0
EXIT_D = 26.0           # exit hole slightly larger than pocket
POCKET_CHAMFER = 1.2    # chamfer on the pocket top edge (anti-pinch)

# Rotating disc
DISC_R = 72.0
DISC_T = 12.0
BOSS_RECESS_D = 15.0    # clears the round gear boss of the servo
BOSS_RECESS_DEPTH = 3.0
HORN_SLOT_DEPTH = 8.5   # vertical play for the horn -> no axial load on servo
HORN_LONG = (36.0, 7.2)   # double-arm horn slot (length, width)
HORN_CROSS = (24.0, 7.2)  # perpendicular slot so the cross horn fits too
HORN_HUB_D = 8.5


def cyl(h, r, r2=None, z=0.0):
    m = Manifold.cylinder(h, r, r if r2 is None else r2)
    return m.translate((0, 0, z))


def box(sx, sy, sz, cx=0.0, cy=0.0, z=0.0):
    return Manifold.cube((sx, sy, sz), center=True).translate((cx, cy, z + sz / 2))


def ring(r_in, r_out, h, z=0.0):
    return cyl(h, r_out, z=z) - cyl(h + 0.02, r_in, z=z - 0.01)


def export(m, path):
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties)[:, :3]
    tris = np.asarray(mesh.tri_verts)
    tm = trimesh.Trimesh(vertices=verts, faces=tris, process=True)
    tm.export(path)
    print(f"{path}: watertight={tm.is_watertight}, bbox={np.round(tm.extents, 1)}")
    return tm


# ---------------- Bottom plate ----------------
plate = cyl(PLATE_T, PLATE_R)

# roller race groove on top face
race_in = RACE_R - RACE_W / 2
race_out = RACE_R + RACE_W / 2
plate -= ring(race_in, race_out, RACE_DEPTH + 0.01, z=PLATE_T - RACE_DEPTH)

# servo body through-hole (shaft on the plate axis)
plate -= box(SERVO_BODY_L, SERVO_BODY_W, PLATE_T + 2, cx=-SERVO_SHAFT_OFFSET, z=-1)

# servo screw pilot holes, from below (tabs sit against the underside)
for sx in (-SERVO_SHAFT_OFFSET - SERVO_HOLE_SPACING / 2,
           -SERVO_SHAFT_OFFSET + SERVO_HOLE_SPACING / 2):
    plate -= cyl(SERVO_SCREW_DEPTH + 0.2, SERVO_SCREW_D / 2, z=-0.1).translate((sx, 0, 0))

# kibble exit hole (at +x), chamfered on top so kibble drops freely
exit_hole = cyl(PLATE_T + 2, EXIT_D / 2, z=-1)
exit_hole += cyl(1.0 + 0.01, EXIT_D / 2, EXIT_D / 2 + 1.0, z=PLATE_T - 1.0)
plate -= exit_hole.translate((POCKET_R, 0, 0))

# mounting holes at 45 deg positions (clear of the exit hole)
for a in (45, 135, 225, 315):
    x = MOUNT_HOLE_R * math.cos(math.radians(a))
    y = MOUNT_HOLE_R * math.sin(math.radians(a))
    plate -= cyl(PLATE_T + 2, MOUNT_HOLE_D / 2, z=-1).translate((x, y, 0))

# ---------------- Rotating disc (printed upside-down: groove side up) ----------------
# Modelled in use orientation: z=0 is the underside facing the plate.
disc = cyl(DISC_T, DISC_R)
disc -= ring(race_in, race_out, RACE_DEPTH + 0.01, z=-0.01)

# centre: recess for the servo gear boss + horn socket (loose, torque only)
disc -= cyl(BOSS_RECESS_DEPTH + 0.01, BOSS_RECESS_D / 2, z=-0.01)
disc -= box(HORN_LONG[0], HORN_LONG[1], HORN_SLOT_DEPTH + 0.01, z=-0.01)
disc -= box(HORN_CROSS[1], HORN_CROSS[0], HORN_SLOT_DEPTH + 0.01, z=-0.01)
disc -= cyl(HORN_SLOT_DEPTH + 0.01, HORN_HUB_D / 2, z=-0.01)

# kibble pocket at +x with anti-pinch chamfer on the top edge
pocket = cyl(DISC_T + 2, POCKET_D / 2, z=-1)
pocket += cyl(POCKET_CHAMFER + 0.01, POCKET_D / 2, POCKET_D / 2 + POCKET_CHAMFER,
              z=DISC_T - POCKET_CHAMFER)
disc -= pocket.translate((POCKET_R, 0, 0))

# flip for printing: flat top face on the bed, groove & socket facing up
disc_print = disc.rotate((180, 0, 0)).translate((0, 0, DISC_T))

# ---------------- Rollers ----------------
c = ROLLER_CHAMFER
roller = (cyl(c, ROLLER_D / 2 - c, ROLLER_D / 2)
          + cyl(ROLLER_L - 2 * c, ROLLER_D / 2, z=c)
          + cyl(c, ROLLER_D / 2, ROLLER_D / 2 - c, z=ROLLER_L - c))

# number of rollers: full complement with >= 1.0 mm between neighbours
n = 1
while 2 * RACE_R * math.sin(math.pi / (n + 1)) >= ROLLER_D + 1.0:
    n += 1
N_ROLLERS = n

cols = math.ceil(math.sqrt(N_ROLLERS))
pitch = ROLLER_D + 3
rollers_set = None
for i in range(N_ROLLERS):
    r = roller.translate(((i % cols) * pitch, (i // cols) * pitch, 0))
    rollers_set = r if rollers_set is None else rollers_set + r

if __name__ == "__main__":
    import os
    os.makedirs("out", exist_ok=True)
    export(plate, "out/bottom_plate.stl")
    export(disc_print, "out/rotating_disc.stl")
    export(roller, "out/roller.stl")
    export(rollers_set, "out/rollers_set.stl")
    # assembled model for checking fit
    asm = plate + disc.translate((0, 0, PLATE_T + FACE_GAP))
    for k in range(N_ROLLERS):
        a = 360 * k / N_ROLLERS
        rr = roller.translate((0, 0, -ROLLER_L / 2)).rotate((0, 90, 0))
        rr = rr.translate((RACE_R, 0, PLATE_T - RACE_DEPTH + ROLLER_D / 2)).rotate((0, 0, a))
        asm += rr
    export(asm, "out/assembly_preview.stl")
    print("Rollers needed:", N_ROLLERS)
