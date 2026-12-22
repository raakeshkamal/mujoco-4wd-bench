#!/usr/bin/env python3
"""Generate assets/buggy_4wd/bench.xml.

Robot: 4WD Arduino buggy converted from STEP to STL (see convert_buggy_step.py).
World: a market aisle scaled 0.35x to suit the 25.7 cm buggy, built with CC0
Poly Haven models/textures plus a generated aisle sign.
"""
from pathlib import Path
import math
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "assets/buggy_4wd"
OUT = BASE / "bench.xml"
S = 0.35  # world scale relative to the 1.9 m / 3.4 m aisle layout

def mesh(m): return f"world/polyhaven/{m}/{m}.obj"
def tex(m): return f"assets/world/polyhaven/{m}/{m}_diff_1k.png"

PRODUCTS = {
    "CheeseBox_01": {"bottom": 0.0, "depth": 0.11},
    "russian_food_cans_01": {"bottom": 0.0, "depth": 0.05},
    "bananas": {"bottom": -0.038, "depth": 0.24},
    "food_apple_01": {"bottom": 0.0, "depth": 0.10},
    "wine_bottles_01": {"bottom": 0.0, "depth": 0.08},
    "cardboard_box_01": {"bottom": -0.007, "depth": 0.52},
    "wooden_crate_01": {"bottom": -0.008, "depth": 0.41},
    "plastic_crate_01": {"bottom": 0.0, "depth": 0.41},
    "multi_cleaner_bottle": {"bottom": 0.0, "depth": 0.09},
}

def quat_from_R(R):
    q = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q, np.asarray(R, dtype=np.float64).reshape(-1))
    return " ".join(f"{x:.6f}" for x in q)

# plane facing the aisle from the back wall: local x=-world y, local y=+world z, local z=-world x
R_SIGN = [[0, 0, -1], [-1, 0, 0], [0, 1, 0]]
Q_SIGN = quat_from_R(R_SIGN)
R_REAR = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
Q_REAR = quat_from_R(R_REAR)

geoms = []
def add(s): geoms.append(s)

asset = []
asset.append('<texture type="skybox" builtin="gradient" rgb1="0.62 0.72 0.82" rgb2="0.92 0.95 0.98" width="512" height="512"/>')
asset.append('<texture name="floor_tex" type="2d" file="assets/world/textures/floor_tiles_08_diff_1k.png"/>')
asset.append(f'<material name="floor_mat" texture="floor_tex" texrepeat="20 20" texuniform="true" reflectance="0.2" specular="0.32" shininess="0.35"/>')
asset.append('<texture name="wall_tex" type="2d" file="assets/world/textures/plaster_wall_diff_1k.png"/>')
asset.append('<material name="wall_mat" texture="wall_tex" texrepeat="6 3" texuniform="true" specular="0.08" shininess="0.1"/>')
asset.append('<texture name="sign_tex" type="2d" file="assets/world/textures/market_sign.png"/>')
asset.append('<material name="sign_mat" texture="sign_tex" specular="0.15" shininess="0.2"/>')
asset.append('<material name="lamp_mat" rgba="1.0 0.98 0.9 1" specular="0.4" shininess="0.5"/>')
asset.append('<material name="strip_mat" rgba="0.10 0.12 0.14 1" specular="0.2" shininess="0.2"/>')
asset.append('<material name="price_yellow" rgba="0.95 0.8 0.2 1"/>')

# Poly Haven world meshes (scaled 0.35)
for m in ["worn_metal_rack"] + list(PRODUCTS):
    asset.append(f'<texture name="tex_{m}" type="2d" file="{tex(m)}"/>')
    asset.append(f'<material name="mat_{m}" texture="tex_{m}" specular="0.32" shininess="0.4"/>')
    asset.append(f'<mesh name="mesh_{m}" file="{mesh(m)}" scale="{S} {S} {S}"/>')

# storage cart, scaled 0.55 within the scaled world
asset.append(f'<mesh name="mesh_cart" file="{mesh("industrial_storage_cart")}" scale="{S*0.55:.5f} {S*0.55:.5f} {S*0.55:.5f}"/>')
asset.append('<texture name="tex_cart" type="2d" file="assets/world/polyhaven/industrial_storage_cart/industrial_storage_cart_diff_1k.png"/>')
asset.append('<material name="mat_cart" texture="tex_cart" specular="0.3" shininess="0.4"/>')

# ---- Robot assets: 4WD Arduino buggy STL groups (converted from STEP) ----
for g in ["chassis_top", "chassis_bottom", "motors", "standoffs", "mounts", "steel",
          "wheel_left_tire", "wheel_left_rim", "wheel_right_tire", "wheel_right_rim"]:
    asset.append(f'<mesh name="buggy_{g}" file="car/{g}.stl"/>')
asset += [
    '<material name="mat_buggy_top" rgba="0.66 0.68 0.71 1" specular="0.3" shininess="0.35"/>',
    '<material name="mat_buggy_bottom" rgba="0.10 0.11 0.12 1" specular="0.28" shininess="0.3"/>',
    '<material name="mat_buggy_motors" rgba="0.91 0.84 0.12 1" specular="0.35" shininess="0.4"/>',
    '<material name="mat_buggy_standoffs" rgba="0.78 0.62 0.20 1" specular="0.4" shininess="0.5"/>',
    '<material name="mat_buggy_mounts" rgba="0.13 0.14 0.15 1" specular="0.3" shininess="0.3"/>',
    '<material name="mat_buggy_steel" rgba="0.70 0.72 0.75 1" specular="0.35" shininess="0.4"/>',
    '<material name="mat_buggy_tire" rgba="0.065 0.065 0.07 1" specular="0.12" shininess="0.2"/>',
    '<material name="mat_buggy_rim" rgba="0.91 0.84 0.12 1" specular="0.3" shininess="0.35"/>',
]

def P(x, y, z):
    return f"{x*S:.4f} {y*S:.4f} {z*S:.4f}"

# ---- Lights ----
add('<light name="store_sun" directional="true" pos="0 0 2.2" dir="-0.2 0.25 -1" diffuse="0.55 0.55 0.52" specular="0.25 0.25 0.25" castshadow="true"/>')
for i, x in enumerate([-2.4, 0.0, 2.4]):
    add(f'<light name="lamp_light_{i}" directional="false" pos="{x*S:.4f} 0 {2.65*S:.4f}" dir="0 0 -1" diffuse="0.55 0.53 0.46" specular="0.12 0.12 0.12" attenuation="0 0 {0.05/S/S:.3f}" cutoff="{5*S:.3f}"/>')

# ---- Floor / walls / ceiling lights (world positions are original layout * S) ----
add(f'<geom name="floor" type="plane" size="0 0 0.05" material="floor_mat" contype="4" conaffinity="7" friction="0.4 0.005 0.0001"/>')
add(f'<geom name="back_wall" type="plane" pos="{P(4.45, 0, 2.0)}" quat="{Q_SIGN}" size="{7*S:.4f} {2*S:.4f} 0.05" material="wall_mat" contype="0" conaffinity="0"/>')
add(f'<geom name="sign" type="plane" pos="{P(4.43, 0, 2.55)}" quat="{Q_SIGN}" size="{0.85*S:.4f} {0.21*S:.4f} 0.05" material="sign_mat" contype="0" conaffinity="0"/>')
add(f'<geom name="rear_wall" type="plane" pos="{P(-4.45, 0, 2.0)}" quat="{Q_REAR}" size="{7*S:.4f} {2*S:.4f} 0.05" material="wall_mat" contype="0" conaffinity="0"/>')
add(f'<geom name="back_wall_col" type="box" pos="{P(4.45, 0, 2.0)}" size="{0.05*S:.4f} {7*S:.4f} {2*S:.4f}" group="3" contype="4" conaffinity="7"/>')
add(f'<geom name="rear_wall_col" type="box" pos="{P(-4.45, 0, 2.0)}" size="{0.05*S:.4f} {7*S:.4f} {2*S:.4f}" group="3" contype="4" conaffinity="7"/>')
for xs in [-2.7, -0.9, 0.9, 2.7]:
    for ys in [-0.75, 0.75]:
        add(f'<geom name="panel_{xs}_{ys}" type="box" pos="{P(xs, ys, 3.02)}" size="{0.48*S:.4f} {0.10*S:.4f} {0.012*S:.4f}" material="lamp_mat" contype="0" conaffinity="0"/>')

# ---- Shelves and products (authoring units; converted with P()/S) ----
SHELF_Z = [0.44, 0.92, 1.42, 1.90]
RACK_X = [-2.40, -1.45, -0.50, 0.45, 1.40, 2.35]
RACK_Y = 2.0

def add_geom(mesh_name, mat_name, x, y, z, yaw=0.0, ctype=0, caff=0, name=None):
    nm = f' name="{name}"' if name else ""
    add(f'<geom{nm} type="mesh" mesh="{mesh_name}" material="{mat_name}" pos="{P(x,y,z)}" euler="0 0 {yaw:.4f}" contype="{ctype}" conaffinity="{caff}"/>')

def add_visual(m, x, y, z, yaw=0.0):
    add_geom(f"mesh_{m}", f"mat_{m}", x, y, z, yaw)

def add_col_box(name, x, y, z, hx, hy, hz, group="3"):
    add(f'<geom name="{name}" type="box" pos="{P(x,y,z)}" size="{hx*S:.4f} {hy*S:.4f} {hz*S:.4f}" group="{group}" contype="4" conaffinity="7"/>')

def prod_z(m, shelf_z):
    return shelf_z - PRODUCTS[m]["bottom"]

def prod_y(side, m, front_bias=0.0):
    sc = side * RACK_Y
    if m == "cardboard_box_01":
        return sc
    if m in ("plastic_crate_01", "wooden_crate_01"):
        return sc - side * 0.07
    if m == "bananas":
        return sc - side * 0.14
    return sc - side * (0.16 + front_bias)

def fill_rack(xc, side, idx):
    yaw = 0.0 if side > 0 else math.pi
    pat = idx % 3
    if pat == 0:
        add_visual("bananas", xc - 0.10, prod_y(side, "bananas"), prod_z("bananas", SHELF_Z[0]), yaw)
        for ox in (0.24, 0.35, 0.30):
            add_visual("food_apple_01", xc + ox, prod_y(side, "food_apple_01", 0.02), SHELF_Z[0], 0.0)
    elif pat == 1:
        add_visual("plastic_crate_01", xc - 0.20, prod_y(side, "plastic_crate_01"), SHELF_Z[0], yaw)
        for ox, oy in ((-0.27, -0.02), (-0.18, 0.07), (-0.27, 0.10), (-0.14, -0.05), (-0.22, 0.03)):
            add_visual("food_apple_01", xc + ox, prod_y(side, "plastic_crate_01") + side * oy, SHELF_Z[0] + 0.075, 0.0)
        for ox in (0.25, 0.35):
            add_visual("multi_cleaner_bottle", xc + ox, prod_y(side, "multi_cleaner_bottle"), SHELF_Z[0], yaw)
    else:
        add_visual("wine_bottles_01", xc - 0.04, prod_y(side, "wine_bottles_01"), SHELF_Z[0], yaw)
        add_visual("food_apple_01", xc + 0.35, prod_y(side, "food_apple_01", 0.02), SHELF_Z[0], 0.0)
        add_visual("food_apple_01", xc + 0.25, prod_y(side, "food_apple_01", 0.02), SHELF_Z[0], 0.0)

    if pat == 0:
        for ox in (-0.29, 0.0, 0.29):
            add_visual("CheeseBox_01", xc + ox, prod_y(side, "CheeseBox_01"), prod_z("CheeseBox_01", SHELF_Z[1]), yaw)
    elif pat == 1:
        for ox in (-0.28, 0.0, 0.28):
            add_visual("russian_food_cans_01", xc + ox, prod_y(side, "russian_food_cans_01"), prod_z("russian_food_cans_01", SHELF_Z[1]), yaw)
        add_visual("multi_cleaner_bottle", xc + 0.40, prod_y(side, "multi_cleaner_bottle"), SHELF_Z[1], yaw)
    else:
        add_visual("CheeseBox_01", xc - 0.25, prod_y(side, "CheeseBox_01"), prod_z("CheeseBox_01", SHELF_Z[1]), yaw)
        add_visual("CheeseBox_01", xc + 0.07, prod_y(side, "CheeseBox_01"), prod_z("CheeseBox_01", SHELF_Z[1]), yaw)
        for ox in (0.31, 0.40):
            add_visual("multi_cleaner_bottle", xc + ox, prod_y(side, "multi_cleaner_bottle"), SHELF_Z[1], yaw)

    if pat == 0:
        add_visual("wine_bottles_01", xc - 0.03, prod_y(side, "wine_bottles_01"), prod_z("wine_bottles_01", SHELF_Z[2]), yaw)
        for ox in (0.31, 0.40):
            add_visual("multi_cleaner_bottle", xc + ox, prod_y(side, "multi_cleaner_bottle"), SHELF_Z[2], yaw)
    elif pat == 1:
        for ox in (-0.28, 0.0, 0.28):
            add_visual("russian_food_cans_01", xc + ox, prod_y(side, "russian_food_cans_01"), prod_z("russian_food_cans_01", SHELF_Z[2]), yaw)
        for ox in (0.36, 0.42):
            add_visual("multi_cleaner_bottle", xc + ox, prod_y(side, "multi_cleaner_bottle"), SHELF_Z[2], yaw)
    else:
        for ox in (-0.29, 0.0, 0.29):
            add_visual("CheeseBox_01", xc + ox, prod_y(side, "CheeseBox_01"), prod_z("CheeseBox_01", SHELF_Z[2]), yaw)
        add_visual("multi_cleaner_bottle", xc + 0.37, prod_y(side, "multi_cleaner_bottle"), SHELF_Z[2], yaw)

    if pat == 0:
        add_visual("cardboard_box_01", xc, prod_y(side, "cardboard_box_01"), prod_z("cardboard_box_01", SHELF_Z[3]), yaw)
    elif pat == 1:
        add_visual("cardboard_box_01", xc, prod_y(side, "cardboard_box_01"), prod_z("cardboard_box_01", SHELF_Z[3]), yaw)
    else:
        add_visual("wooden_crate_01", xc, prod_y(side, "wooden_crate_01"), prod_z("wooden_crate_01", SHELF_Z[3]), yaw)

for side in (1, -1):
    for i, xc in enumerate(RACK_X):
        add_geom("mesh_worn_metal_rack", "mat_worn_metal_rack", xc, side * RACK_Y, 0.0, 0.0)
        add_col_box(f"rack_col_{side}_{i}", xc, side * RACK_Y, 0.95, 0.4575, 0.30, 0.95)
        fill_rack(xc, side, i)

add_geom("mesh_cart", "mat_cart", 3.55, 0.85, 0.0, 0.35)
add_col_box("storage_cart_col", 3.55, 0.85, 0.38, 0.44, 0.30, 0.38)
add_visual("cardboard_box_01", 3.35, -0.95, prod_z("cardboard_box_01", 0.0), 0.3)
add_visual("cardboard_box_01", 3.35, -0.95, prod_z("cardboard_box_01", 0.34), -0.12)
add_visual("wooden_crate_01", -3.75, 0.95, prod_z("wooden_crate_01", 0.0), 0.15)

for side in (1, -1):
    for i, xc in enumerate(RACK_X):
        for j, z in enumerate([0.38, 0.86, 1.36]):
            add(f'<geom name="tag_{side}_{i}_{j}" type="box" pos="{P(xc, side*(RACK_Y-0.305), z)}" size="{0.11*S:.4f} {0.004*S:.4f} {0.035*S:.4f}" material="price_yellow" contype="0" conaffinity="0"/>')
        add(f'<geom name="strip_{side}_{i}" type="box" pos="{P(xc, side*(RACK_Y-0.302), 0.44)}" size="{0.4575*S:.4f} {0.004*S:.4f} {0.02*S:.4f}" material="strip_mat" contype="0" conaffinity="0"/>')

# ---- Robot: 4WD Arduino buggy (dimensions from its STEP) ----
WHEEL_R = 0.0336
FRONT_X = 0.0586
REAR_X = -0.0586
HALF_TRACK = 0.0626
WHEEL_Z = 0.0336
wheel_defs = [
    ("front_left_wheel", "front_left_joint", "front_left_motor", FRONT_X, HALF_TRACK, "left"),
    ("front_right_wheel", "front_right_joint", "front_right_motor", FRONT_X, -HALF_TRACK, "right"),
    ("rear_left_wheel", "rear_left_joint", "rear_left_motor", REAR_X, HALF_TRACK, "left"),
    ("rear_right_wheel", "rear_right_joint", "rear_right_motor", REAR_X, -HALF_TRACK, "right"),
]
robot = []
robot.append('<body name="chassis" pos="0 0 0">')
robot.append('  <freejoint name="root"/>')
robot.append('  <inertial pos="0 0 0.036" mass="0.45" diaginertia="0.00080 0.00225 0.00295"/>')
robot.append('  <geom name="chassis_collision" type="box" pos="0 0 0.034" size="0.121 0.071 0.017" group="3" contype="1" conaffinity="1"/>')
for g, mat in [("chassis_top", "mat_buggy_top"), ("chassis_bottom", "mat_buggy_bottom"),
               ("motors", "mat_buggy_motors"), ("standoffs", "mat_buggy_standoffs"),
               ("mounts", "mat_buggy_mounts"), ("steel", "mat_buggy_steel")]:
    robot.append(f'  <geom name="vis_buggy_{g}" type="mesh" mesh="buggy_{g}" material="{mat}" contype="0" conaffinity="0"/>')
# Sensor sites sit in the real holes of the top plate (CAD measurements).
# imu_site: middle plate hole, slightly behind x=0, 2 mm above the 50.3 mm deck.
# lidar_site: front plate hole, 99.1 mm ahead of the wheel midpoint, scan plane level.
robot.append('  <site name="imu_site" pos="-0.0039 0 0.052" size="0.0015"/>')
robot.append('  <site name="lidar_site" pos="0.0991 0 0.070" size="0.0015"/>')
for body, joint, motor, x, y, side in wheel_defs:
    robot.append(f'  <body name="{body}" pos="{x} {y} {WHEEL_Z}">')
    robot.append(f'    <joint name="{joint}" type="hinge" axis="0 1 0" damping="0.0015" frictionloss="0.0005" armature="0.00001"/>')
    robot.append('    <inertial pos="0 0 0" mass="0.055" diaginertia="0.0000186 0.0000310 0.0000186"/>')
    robot.append('    <geom name="%s_col" type="cylinder" size="0.0336 0.0129" quat="0.7071068 0.7071068 0 0" group="3" contype="2" conaffinity="2" friction="0.35 0.005 0.0001"/>' % body)
    robot.append(f'    <geom name="{body}_tire" type="mesh" mesh="buggy_wheel_{side}_tire" material="mat_buggy_tire" contype="0" conaffinity="0"/>')
    robot.append(f'    <geom name="{body}_rim" type="mesh" mesh="buggy_wheel_{side}_rim" material="mat_buggy_rim" contype="0" conaffinity="0"/>')
    robot.append('  </body>')
robot.append('</body>')
robot_act = ['<actuator>']
for body, joint, motor, x, y, side in wheel_defs:
    robot_act.append(f'  <motor name="{motor}" joint="{joint}" gear="1" ctrlrange="-0.07 0.07"/>')
robot_act.append('</actuator>')
robot_sensors = [
    '<sensor>',
    '  <accelerometer name="imu_accel" site="imu_site"/>',
    '  <gyro name="imu_gyro" site="imu_site"/>',
    '  <framequat name="imu_quat" objtype="site" objname="imu_site"/>',
    '</sensor>',
]

xml = []
xml.append('<mujoco model="buggy_4wd_market_bench">')
xml.append('  <compiler angle="radian" meshdir="assets" texturedir="." autolimits="true"/>')
xml.append('  <option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/>')
xml.append('  <visual>')
xml.append('    <headlight ambient="0.34 0.34 0.36" diffuse="0.42 0.42 0.42" specular="0.14 0.14 0.14"/>')
xml.append('    <global azimuth="0" elevation="-12" fovy="55" offwidth="1920" offheight="1080"/>')
xml.append('    <quality shadowsize="2048"/>')
xml.append('    <map znear="0.005" zfar="60"/>')
xml.append('  </visual>')
xml.append('  <statistic center="0 0 0.25" extent="0.8"/>')
xml.append('  <asset>')
for a in asset: xml.append('    ' + a)
xml.append('  </asset>')
xml.append('  <worldbody>')
for g in geoms: xml.append('    ' + g)
for line in robot: xml.append('    ' + line)
xml.append('  </worldbody>')
for line in robot_act: xml.append('  ' + line)
for line in robot_sensors: xml.append('  ' + line)
xml.append('</mujoco>')
OUT.write_text("\n".join(xml) + "\n")
print("wrote", OUT, len(geoms), "world geoms,", len(asset), "assets")
