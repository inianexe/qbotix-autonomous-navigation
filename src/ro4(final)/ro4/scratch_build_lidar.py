import numpy as np
import os

meshes_dir = '/home/aruna/Downloads/ro4(final)/ro4/rover_final_assembly_urdf/meshes'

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
        header = b'RO4 Livox & Mount Export (meters)' + b' ' * (80 - len('RO4 Livox & Mount Export (meters)'))
        f.write(header[:80])
        f.write(np.uint32(N).tobytes())
        out_arr.tofile(f)
    print(f"Saved {filename}: {N} triangles, {os.path.getsize(filename)/1024:.1f} KB")

def make_box(min_pt, max_pt):
    x0, y0, z0 = min_pt
    x1, y1, z1 = max_pt
    v = np.array([
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]
    ], dtype=np.float32)
    faces = [
        [0, 2, 1], [0, 3, 2], # bottom
        [4, 5, 6], [4, 6, 7], # top
        [1, 6, 5], [1, 2, 6], # +X
        [0, 4, 7], [0, 7, 3], # -X
        [3, 7, 6], [3, 6, 2], # +Y
        [0, 1, 5], [0, 5, 4]  # -Y
    ]
    return v[faces]

def make_cylinder(center_bottom, radius, height, n_segments=36):
    angles = np.linspace(0, 2*np.pi, n_segments, endpoint=False)
    cos_a = np.cos(angles)
    sin_a = np.sin(angles)
    tris = []
    cb = np.array(center_bottom, dtype=np.float32)
    
    p_bot = np.zeros((n_segments, 3), dtype=np.float32)
    p_top = np.zeros((n_segments, 3), dtype=np.float32)
    p_bot[:, 0] = cb[0] + radius * cos_a
    p_bot[:, 1] = cb[1] + radius * sin_a
    p_bot[:, 2] = cb[2]
    p_top[:, 0] = p_bot[:, 0]
    p_top[:, 1] = p_bot[:, 1]
    p_top[:, 2] = cb[2] + height
    c_top = cb + np.array([0, 0, height], dtype=np.float32)
    
    for i in range(n_segments):
        ni = (i + 1) % n_segments
        tris.append([p_bot[i], p_top[i], p_top[ni]])
        tris.append([p_bot[i], p_top[ni], p_bot[ni]])
        tris.append([cb, p_bot[ni], p_bot[i]])
        tris.append([c_top, p_top[i], p_top[ni]])
    return np.array(tris, dtype=np.float32)

def make_dome(center_base, radius, height, n_lat=20, n_lon=36, top_flat_r=0.012):
    tris = []
    cb = np.array(center_base, dtype=np.float32)
    # Stop before apex if top is flat
    max_lat = np.arccos(top_flat_r / radius) if top_flat_r < radius else np.pi/2
    lats = np.linspace(0, max_lat, n_lat)
    lons = np.linspace(0, 2*np.pi, n_lon, endpoint=False)
    
    grid = np.zeros((n_lat, n_lon, 3), dtype=np.float32)
    for i, lat in enumerate(lats):
        z = height * np.sin(lat)
        r = radius * np.cos(lat)
        for j, lon in enumerate(lons):
            grid[i, j] = cb + np.array([r * np.cos(lon), r * np.sin(lon), z], dtype=np.float32)
            
    for i in range(n_lat - 1):
        for j in range(n_lon):
            nj = (j + 1) % n_lon
            tris.append([grid[i, j], grid[i+1, j], grid[i+1, nj]])
            tris.append([grid[i, j], grid[i+1, nj], grid[i, nj]])
            
    # Flat top cap
    c_top = cb + np.array([0, 0, height * np.sin(max_lat)], dtype=np.float32)
    for j in range(n_lon):
        nj = (j + 1) % n_lon
        tris.append([c_top, grid[n_lat-1, j], grid[n_lat-1, nj]])
        
    return np.array(tris, dtype=np.float32)

def build_livox_mid360():
    # Real Livox Mid-360: 65mm x 65mm x 60mm
    all_tris = []
    
    # 1. Base Housing Block (65x65x36 mm), centered in X, Y, sitting at Z=0
    # Add vertical heat-sink cooling fins on -Y and +Y sides (exactly matching user image)
    # Main central body core: 65mm x 53mm x 36mm
    all_tris.append(make_box([-0.0325, -0.0265, 0.0], [0.0325, 0.0265, 0.036]))
    
    # Front and rear solid walls:
    all_tris.append(make_box([-0.0325, -0.0325, 0.0], [-0.0265, 0.0325, 0.036]))
    all_tris.append(make_box([ 0.0265, -0.0325, 0.0], [ 0.0325, 0.0325, 0.036]))
    
    # Bottom plate:
    all_tris.append(make_box([-0.0325, -0.0325, 0.0], [0.0325, 0.0325, 0.005]))
    
    # Cooling fins on -Y side (6 vertical fin ridges extending out to Y = -0.0325)
    fin_xs = np.linspace(-0.022, 0.022, 6)
    for fx in fin_xs:
        # Fin blade on -Y side
        all_tris.append(make_box([fx - 0.002, -0.0325, 0.005], [fx + 0.002, -0.0265, 0.036]))
        # Fin blade on +Y side
        all_tris.append(make_box([fx - 0.002,  0.0265, 0.005], [fx + 0.002,  0.0325, 0.036]))
        
    # 2. Optical Collar Ring (diameter 60mm, height 6mm from Z=0.036 to 0.042)
    all_tris.append(make_cylinder([0, 0, 0.036], 0.030, 0.006, n_segments=48))
    # Beveled rim
    all_tris.append(make_cylinder([0, 0, 0.041], 0.0285, 0.002, n_segments=48))
    
    # 3. Optical Glass Dome (diameter 56mm, height 18mm from Z=0.042 to 0.060)
    all_tris.append(make_dome([0, 0, 0.042], 0.028, 0.018, n_lat=24, n_lon=48, top_flat_r=0.012))
    
    # 4. Top Optical Window Cap (circular flat cap of diameter 24mm at Z=0.0601)
    all_tris.append(make_cylinder([0, 0, 0.059], 0.0125, 0.0015, n_segments=36))

    # 5. Base mounting flange ring & connector detail on bottom
    all_tris.append(make_cylinder([0, 0, 0.0], 0.015, 0.003, n_segments=24))
    
    return np.concatenate(all_tris, axis=0)

def build_lidar_mount():
    # Mount bracket attached to the front chassis plate at X = 0.297, Y = -0.03815, Z = -0.210
    # In lidar_mount_link local frame:
    # (0, 0, 0) is the attachment point on the front plate surface.
    # The mount extrudes forward in +X.
    # Angle of platform: 30 degrees (0.523599 rad pitch down)
    all_tris = []
    
    # 1. Backplate (attaches flush to chassis front face)
    # Width: 110mm (Y: -0.055 to +0.055), Height: 80mm (Z: -0.040 to +0.040), Thickness: 8mm (X: 0 to 0.008)
    all_tris.append(make_box([0.0, -0.055, -0.040], [0.008, 0.055, 0.040]))
    
    # 4 Bolt bosses on backplate
    for by in [-0.040, 0.040]:
        for bz in [-0.025, 0.025]:
            all_tris.append(make_cylinder([0.008, by, bz], 0.006, 0.003, n_segments=16))

    # 2. Main cantilever extension arms (extruding forward in +X)
    # Left rib
    all_tris.append(make_box([0.008, -0.045, -0.035], [0.080, -0.037, 0.025]))
    # Right rib
    all_tris.append(make_box([0.008,  0.037, -0.035], [0.080,  0.045, 0.025]))
    # Bottom shelf support
    all_tris.append(make_box([0.008, -0.040, -0.038], [0.075,  0.040, -0.028]))
    
    # Gusset triangular braces (simulated with stepped boxes)
    for step in range(5):
        xs = 0.008 + step * 0.014
        xe = xs + 0.014
        zs = -0.038 + step * 0.010
        ze = zs + 0.010
        all_tris.append(make_box([xs, -0.045, zs], [xe, -0.037, ze]))
        all_tris.append(make_box([xs,  0.037, zs], [xe,  0.045, ze]))

    # 3. Angled Mounting Platform:
    # Centered at (X=0.075, Y=0.0, Z=0.015), rotated by pitch angle theta = 30 deg (0.523599 rad)
    # In platform frame: box size 80mm x 80mm x 8mm thick: [-0.040, -0.040, -0.008] to [0.040, 0.040, 0.0]
    p_box = make_box([-0.042, -0.042, -0.008], [0.042, 0.042, 0.0])
    
    # Rotate by pitch = 30 deg (about Y axis):
    # R_y(theta): x' = x*cos + z*sin, y' = y, z' = -x*sin + z*cos
    theta = np.deg2rad(30.0)
    cos_t = np.cos(theta)
    sin_t = np.sin(theta)
    R_y = np.array([
        [ cos_t, 0.0, sin_t],
        [   0.0, 1.0,   0.0],
        [-sin_t, 0.0, cos_t]
    ], dtype=np.float32)
    
    p_rotated = np.einsum('ij,abj->abi', R_y, p_box)
    p_shifted = p_rotated + np.array([0.075, 0.0, 0.015], dtype=np.float32)
    all_tris.append(p_shifted)
    
    # Platform connector gusset linking back of platform to cantilever arms
    all_tris.append(make_box([0.045, -0.038, -0.015], [0.075, 0.038, 0.010]))
    
    return np.concatenate(all_tris, axis=0)

livox_mesh = build_livox_mid360()
save_stl(os.path.join(meshes_dir, 'livox_mid360.stl'), livox_mesh)

mount_mesh = build_lidar_mount()
save_stl(os.path.join(meshes_dir, 'lidar_mount.stl'), mount_mesh)

print("LiDAR and mount meshes generated successfully!")
