import struct
import numpy as np
from scipy.sparse import csgraph, csr_matrix
import os
import shutil

meshes_dir = '/home/aruna/Downloads/ro4(final)/ro4/rover_final_assembly_urdf/meshes'
orig_chassis_path = os.path.join(meshes_dir, 'chassis.stl')
backup_path = os.path.join(meshes_dir, 'chassis_full_assembly.stl.bak')

if not os.path.exists(backup_path):
    print(f"Creating backup of original chassis.stl to {backup_path}")
    shutil.copy2(orig_chassis_path, backup_path)

print("Loading original chassis.stl...")
with open(orig_chassis_path, 'rb') as f:
    f.seek(84)
    dt = np.dtype([('normal', '<f4', (3,)), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    data = np.fromfile(f, dtype=dt)

print(f"Loaded {len(data)} triangles.")
v = data['v'].reshape(-1, 3)
v_rounded = np.round(v, 2)
unique_v, inverse = np.unique(v_rounded, axis=0, return_inverse=True)
tri_v = inverse.reshape(-1, 3)
n_v = len(unique_v)
edges_i = np.concatenate([tri_v[:, 0], tri_v[:, 1], tri_v[:, 2]])
edges_j = np.concatenate([tri_v[:, 1], tri_v[:, 2], tri_v[:, 0]])
adj = csr_matrix((np.ones(len(edges_i), dtype=bool), (edges_i, edges_j)), shape=(n_v, n_v))
n_comp, labels_v = csgraph.connected_components(adj, directed=False)
tri_labels = labels_v[tri_v[:, 0]]
comp_sizes = np.bincount(tri_labels)

wheel_targets = {
    'wheel_left_front': np.array([ 503.0, -446.0, -478.0]),
    'wheel_left_middle': np.array([   8.7, -446.0, -478.0]),
    'wheel_left_rear': np.array([-491.3, -446.0, -478.0]),
    'wheel_right_front': np.array([ 500.0,  368.0, -483.0]),
    'wheel_right_middle': np.array([   8.7,  368.0, -478.0]),
    'wheel_right_rear': np.array([-491.3,  368.0, -478.0]),
}

group_comps = {
    'wheel_left_front': [],
    'wheel_left_middle': [],
    'wheel_left_rear': [],
    'wheel_right_front': [],
    'wheel_right_middle': [],
    'wheel_right_rear': [],
    'bogie_left': [],
    'bogie_right': [],
    'rocker_left': [],
    'rocker_right': [],
    'old_lidar': [],
    'chassis': []
}

bogie_left_set = {131, 136, 143, 157, 185, 191, 211, 219}
bogie_right_set = {132, 137, 144, 158, 186, 192, 213, 220}
rocker_left_set = {173, 201, 224, 233, 235, 249, 261, 267}
rocker_right_set = {174, 202, 225, 234, 236, 250, 262, 268}

for c in range(n_comp):
    if comp_sizes[c] == 0: continue
    mask = (tri_labels == c)
    v_c = v.reshape(-1, 3, 3)[mask].reshape(-1, 3)
    mn, mx = v_c.min(axis=0), v_c.max(axis=0)
    cen = (mn + mx) / 2
    
    # Old lidar
    if c == 172 or (cen[0] < -180 and cen[0] > -285 and cen[1] < -120 and cen[1] > -210 and cen[2] > -70 and cen[2] < 40):
        group_comps['old_lidar'].append(c)
        continue

    # Wheels
    is_w = False
    for wname, wt in wheel_targets.items():
        if np.linalg.norm(cen - wt) < 90:
            group_comps[wname].append(c)
            is_w = True
            break
    if is_w: continue

    if c in bogie_left_set:
        group_comps['bogie_left'].append(c)
    elif c in bogie_right_set:
        group_comps['bogie_right'].append(c)
    elif c in rocker_left_set:
        group_comps['rocker_left'].append(c)
    elif c in rocker_right_set:
        group_comps['rocker_right'].append(c)
    else:
        group_comps['chassis'].append(c)

# Helper to save binary STL
def save_stl(filename, triangles_m):
    # triangles_m: (N, 3, 3) in METERS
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
    print(f"Saved {filename}: {N} triangles, {os.path.getsize(filename)/1024:.1f} KB")

# Joint world origins in mm
origins_mm = {
    'chassis': np.array([0.0, 0.0, 0.0]),
    'rocker_left': np.array([0.0, -355.65, -194.79]),
    'rocker_right': np.array([0.0, 279.35, -194.79]),
    'bogie_left': np.array([-241.34, -355.65, -334.13]),
    'bogie_right': np.array([-241.34, 279.35, -334.13]),
    'wheel_left_front': np.array([503.0, -521.45, -478.27]),
    'wheel_left_middle': np.array([8.66, -521.45, -478.47]),
    'wheel_left_rear': np.array([-491.34, -521.45, -478.47]),
    'wheel_right_front': np.array([500.0, 443.15, -483.47]),
    'wheel_right_middle': np.array([8.66, 443.15, -478.47]),
    'wheel_right_rear': np.array([-491.34, 443.15, -478.47]),
}

# Export separated rover parts
for gname, clist in group_comps.items():
    if gname == 'old_lidar':
        print(f"Skipping {gname} ({len(clist)} components)")
        continue
    mask = np.isin(tri_labels, clist)
    tris = data['v'][mask].astype(np.float32) # (N, 3, 3) in mm
    
    # Shift to local frame and scale to meters
    origin = origins_mm[gname]
    tris_local_m = (tris - origin) / 1000.0
    
    out_file = os.path.join(meshes_dir, f"{gname}.stl")
    save_stl(out_file, tris_local_m)

print("Rover parts extracted successfully!")
