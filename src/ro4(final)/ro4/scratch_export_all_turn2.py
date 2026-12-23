import numpy as np
from scipy.sparse import csgraph, csr_matrix
import os

meshes_dir = '/home/aruna/Downloads/ro4(final)/ro4/rover_final_assembly_urdf/meshes'
orig_path = os.path.join(meshes_dir, 'chassis_full_assembly.stl.bak')

print("Loading original full assembly...")
with open(orig_path, 'rb') as f:
    f.seek(84)
    dt = np.dtype([('normal', '<f4', (3,)), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    data = np.fromfile(f, dtype=dt)

N_tris = len(data)
print(f"Loaded {N_tris} triangles.")

# Invert X and Y (180 deg Z-rotation) so Arm and Bogie are at +X (FRONT)
raw_v = data['v'].copy()
v_rot = raw_v.copy()
v_rot[:, :, 0] = -raw_v[:, :, 0]
v_rot[:, :, 1] = -raw_v[:, :, 1]

v_flat = v_rot.reshape(-1, 3)
v_rounded = np.round(v_flat, 2)
unique_v, inverse = np.unique(v_rounded, axis=0, return_inverse=True)
tri_v = inverse.reshape(-1, 3)
n_v = len(unique_v)
edges_i = np.concatenate([tri_v[:, 0], tri_v[:, 1], tri_v[:, 2]])
edges_j = np.concatenate([tri_v[:, 1], tri_v[:, 2], tri_v[:, 0]])
adj = csr_matrix((np.ones(len(edges_i), dtype=bool), (edges_i, edges_j)), shape=(n_v, n_v))
n_comp, labels_v = csgraph.connected_components(adj, directed=False)
tri_labels = labels_v[tri_v[:, 0]]
comp_sizes = np.bincount(tri_labels)

comp_info = {}
for c in range(n_comp):
    if comp_sizes[c] == 0: continue
    mask = (tri_labels == c)
    v_c = v_flat.reshape(-1, 3, 3)[mask].reshape(-1, 3)
    mn, mx = v_c.min(axis=0), v_c.max(axis=0)
    cen = (mn + mx) / 2
    comp_info[c] = {'size': comp_sizes[c], 'min': mn, 'max': mx, 'cen': cen}

groups = {
    'wheel_left_front': [],
    'wheel_right_front': [],
    'wheel_left_middle': [],
    'wheel_right_middle': [],
    'wheel_left_rear': [],
    'wheel_right_rear': [],
    'bogie_left': [],
    'bogie_right': [],
    'rocker_left': [],
    'rocker_right': [],
    'arm_base': [],
    'arm_link_1': [],
    'arm_link_2': [],
    'arm_wrist': [],
    'arm_gripper': [],
    'old_lidar': [],
    'chassis': []
}

wheel_tire_targets = {
    'wheel_left_front': np.array([ 491.3,  446.4, -478.5]),
    'wheel_right_front': np.array([ 491.3, -368.2, -478.5]),
    'wheel_left_middle': np.array([  -8.7,  446.4, -478.5]),
    'wheel_right_middle': np.array([  -8.7, -368.2, -478.5]),
    'wheel_left_rear': np.array([-503.0,  446.4, -478.3]),
    'wheel_right_rear': np.array([-500.0, -368.2, -483.5]),
}

for c, info in comp_info.items():
    cen = info['cen']
    mn = info['min']
    mx = info['max']
    
    # 1. Old Lidar
    if cen[0] > 180 and cen[0] < 285 and cen[1] > 120 and cen[1] < 210 and cen[2] > -70 and cen[2] < 40:
        groups['old_lidar'].append(c)
        continue
        
    # 2. Wheels (rotating part: tire, inner hub, outer hub, cap, spacer)
    is_wheel_part = False
    for wname, wt in wheel_tire_targets.items():
        dist_xz = np.linalg.norm([cen[0] - wt[0], cen[2] - wt[2]])
        if dist_xz < 40 and np.abs(cen[1] - wt[1]) < 90:
            groups[wname].append(c)
            is_wheel_part = True
            break
    if is_wheel_part:
        continue

    # 3. Robotic Arm
    if cen[0] > -50 and mn[2] > -112:
        if cen[2] < 10:
            groups['arm_base'].append(c)
        elif cen[2] < 260:
            groups['arm_link_1'].append(c)
        elif cen[2] < 780:
            groups['arm_link_2'].append(c)
        elif cen[2] < 960:
            groups['arm_wrist'].append(c)
        else:
            groups['arm_gripper'].append(c)
        continue

    # 4. Suspension & Wheel Motors
    if cen[1] > 200:
        # Left side
        if np.abs(cen[0]) < 25 and np.abs(cen[2] - (-194.8)) < 25 and (mx[0]-mn[0]) < 50:
            if (mx[1] - mn[1]) <= 25.0:
                groups['chassis'].append(c)
                continue
        if cen[0] > 150:
            if cen[0] < 240 and cen[2] > -375 and (mx[0] - mn[0]) > 200:
                groups['rocker_left'].append(c)
            elif cen[0] > 300 and cen[2] < -350:
                groups['bogie_left'].append(c)
            elif np.linalg.norm([cen[0] - 241.3, cen[2] - (-334.1)]) < 60:
                groups['bogie_left'].append(c)
            else:
                groups['bogie_left'].append(c)
        elif cen[0] > -150:
            if cen[2] < -380:
                groups['bogie_left'].append(c)
            else:
                groups['rocker_left'].append(c)
        else:
            groups['rocker_left'].append(c)
            
    elif cen[1] < -200:
        # Right side
        if np.abs(cen[0]) < 25 and np.abs(cen[2] - (-194.8)) < 25 and (mx[0]-mn[0]) < 50:
            if (mx[1] - mn[1]) <= 25.0:
                groups['chassis'].append(c)
                continue
        if cen[0] > 150:
            if cen[0] < 240 and cen[2] > -375 and (mx[0] - mn[0]) > 200:
                groups['rocker_right'].append(c)
            elif cen[0] > 300 and cen[2] < -350:
                groups['bogie_right'].append(c)
            elif np.linalg.norm([cen[0] - 241.3, cen[2] - (-334.1)]) < 60:
                groups['bogie_right'].append(c)
            else:
                groups['bogie_right'].append(c)
        elif cen[0] > -150:
            if cen[2] < -380:
                groups['bogie_right'].append(c)
            else:
                groups['rocker_right'].append(c)
        else:
            groups['rocker_right'].append(c)
    else:
        groups['chassis'].append(c)

# Helper to save binary STL
def save_stl(filename, triangles_m):
    N = len(triangles_m)
    e1 = triangles_m[:, 1] - triangles_m[:, 0]
    e2 = triangles_m[:, 2] - triangles_m[:, 0]
    normals = np.cross(e1, e2)
    norm = np.linalg.norm(normals, axis=1, keepdims=True)
    norm[norm == 0] = 1.0
    normals = normals / norm
    
    dt_out = np.dtype([('normal', '<f4', (3,)), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    out_arr = np.zeros(N, dtype=dt_out)
    out_arr['normal'] = normals
    out_arr['v'] = triangles_m
    out_arr['attr'] = 0
    
    with open(filename, 'wb') as f:
        header = b'RO4 URDF STL Export (meters)' + b' ' * (80 - len('RO4 URDF STL Export (meters)'))
        f.write(header[:80])
        f.write(np.uint32(N).tobytes())
        out_arr.tofile(f)
    print(f"Saved {os.path.basename(filename)}: {N:6d} triangles, {os.path.getsize(filename)/1024:.1f} KB")

# World origin of each link in millimeters
link_world_origins_mm = {
    'chassis': np.array([0.0, 0.0, 0.0]),
    'rocker_left': np.array([0.0, 355.65, -194.79]),
    'rocker_right': np.array([0.0, -279.35, -194.79]),
    'bogie_left': np.array([241.34, 355.65, -334.13]),
    'bogie_right': np.array([241.34, -279.35, -334.13]),
    'wheel_left_front': np.array([491.34, 521.45, -478.47]),
    'wheel_right_front': np.array([491.34, -443.15, -478.47]),
    'wheel_left_middle': np.array([-8.66, 521.45, -478.47]),
    'wheel_right_middle': np.array([-8.66, -443.15, -478.47]),
    'wheel_left_rear': np.array([-503.0, 521.45, -478.27]),
    'wheel_right_rear': np.array([-500.0, -443.15, -483.47]),
    'arm_base': np.array([232.0, 38.15, -90.79]),
    'arm_link_1': np.array([240.66, 131.8, -13.29]),
    'arm_link_2': np.array([776.87, 101.3, 299.23]),
    'arm_wrist': np.array([627.02, 68.3, 858.5]),
    'arm_gripper': np.array([677.85, 68.3, 978.5]),
}

file_map = {
    'chassis': 'chassis.stl',
    'rocker_left': 'rocker_left.stl',
    'rocker_right': 'rocker_right.stl',
    'bogie_left': 'bogie_left.stl',
    'bogie_right': 'bogie_right.stl',
    'wheel_left_front': 'wheel_left_front.stl',
    'wheel_right_front': 'wheel_right_front.stl',
    'wheel_left_middle': 'wheel_left_middle.stl',
    'wheel_right_middle': 'wheel_right_middle.stl',
    'wheel_left_rear': 'wheel_left_rear.stl',
    'wheel_right_rear': 'wheel_right_rear.stl',
    'arm_base': 'arm_base.stl',
    'arm_link_1': 'arm_link_1.stl',
    'arm_link_2': 'arm_link_2.stl',
    'arm_wrist': 'arm_wrist.stl',
    'arm_gripper': 'arm_gripper.stl',
}

for gname, fname in file_map.items():
    clist = groups[gname]
    mask = np.isin(tri_labels, clist)
    tris = v_rot[mask].astype(np.float32)
    orig = link_world_origins_mm[gname]
    tris_local_m = (tris - orig) / 1000.0
    out_file = os.path.join(meshes_dir, fname)
    save_stl(out_file, tris_local_m)

print("All rover links exported successfully!")
