"""
Sci-fi side-by-side: video (left) + interactive 3D orbit (right).
Qt5Agg backend for interactive 3D + smooth playback.
"""
import csv, sys
from pathlib import Path
import cv2
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa
from matplotlib.animation import FuncAnimation

# ─── Sci-fi color palette ───
BG     = '#0a0e1a'  # deep space
GRID   = '#1a2a4a'  # dim blue grid
WALL   = '#3a5a8a'  # wall surface
TAG    = '#ffaa00'  # amber tag
TRAJ   = '#00d4ff'  # cyan track
DRONE  = '#ff6a00'  # orange body
FWD    = '#ff2244'  # nose red
RIGHT  = '#33ff66'  # wing green
TEXT   = '#c0d0e0'  # text
NORM   = '#4488ff'  # wall normal
TRACK  = '#00ff88'  # OK status
LOST   = '#ff4444'  # lost

def quat_to_rot(qw, qx, qy, qz):
    return np.array([
        [1-2*(qy*qy+qz*qz), 2*(qx*qy-qw*qz),   2*(qx*qz+qw*qy)],
        [2*(qx*qy+qw*qz),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qw*qx)],
        [2*(qx*qz-qw*qy),   2*(qy*qz+qw*qx),   1-2*(qx*qx+qy*qy)],
    ])

ROOT = Path(__file__).parent.parent

# ─── Load CSV ───
csv_files = sorted((ROOT/'output'/'csv').glob('pose_log_*.csv'))
rows = []
with open(csv_files[-1]) as f:
    for r in csv.DictReader(f):
        qw,qx,qy,qz = (float(r[k]) for k in ['fused_q_w','fused_q_x','fused_q_y','fused_q_z'])
        rows.append({
            'fid': int(r['frame_id']),
            't': np.array([float(r['fused_t_x']), float(r['fused_t_y']), float(r['fused_t_z'])]),
            'R': quat_to_rot(qw,qx,qy,qz),
            'dist': float(r['fused_distance_m']),
            'tags': int(r['total_tags']),
        })
N = len(rows)
print(f"[OK] CSV: {csv_files[-1].name} ({N} frames)")

# ─── Open video ───
vid = sorted((ROOT/'videos').glob('*.mp4'))[-1]
cap = cv2.VideoCapture(str(vid))
total_f = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
vw, vh = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
fps = cap.get(cv2.CAP_PROP_FPS)
print(f"[OK] Video: {vid.name} ({total_f}f, {vw}x{vh}, {fps:.1f}fps)")

# ─── Precompute camera-in-wall poses ───
poses = []
for d in rows:
    p = -d['R'].T @ d['t']
    poses.append(np.array([p[0], p[2], p[1]]))
pxs = [p[0] for p in poses]; pys = [p[1] for p in poses]; pzs = [p[2] for p in poses]

# ─── Figure setup ───
plt.style.use('dark_background')
fig = plt.figure(figsize=(18, 9), facecolor=BG)
fig.canvas.manager.set_window_title('AprilTag 3D Sense — SCi-Fi')

# Left: video
ax_vid = fig.add_axes([0.01, 0.01, 0.44, 0.98])
ax_vid.axis('off'); ax_vid.set_facecolor(BG)
cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
ret, f0 = cap.read()
if ret:
    rgb0 = cv2.cvtColor(f0, cv2.COLOR_BGR2RGB)
else:
    rgb0 = np.zeros((vh, vw, 3), dtype=np.uint8)
img_disp = ax_vid.imshow(rgb0)
fid_text = ax_vid.text(10, vh-15, '', color=TRACK, fontsize=10,
                       fontfamily='monospace', fontweight='bold',
                       bbox=dict(boxstyle='round,pad=0.3', facecolor='#000000aa', edgecolor='none'))

# Right: 3D
ax3d = fig.add_axes([0.48, 0.01, 0.51, 0.98], projection='3d', facecolor=BG)
ax3d.set_facecolor(BG)
ax3d.xaxis.pane.fill = False; ax3d.yaxis.pane.fill = False; ax3d.zaxis.pane.fill = False
ax3d.xaxis.pane.set_edgecolor(GRID); ax3d.yaxis.pane.set_edgecolor(GRID); ax3d.zaxis.pane.set_edgecolor(GRID)
ax3d.tick_params(colors=TEXT, labelsize=7)
for a in [ax3d.xaxis, ax3d.yaxis, ax3d.zaxis]:
    a.label.set_color(TEXT); a.label.set_fontsize(8)
ax3d.set_xlabel('Right →'); ax3d.set_ylabel('← Depth →'); ax3d.set_zlabel('↑ Elevation')
ax3d.set_title('3D POSE — ORBIT VIEW', color=TEXT, fontsize=11, fontweight='bold', fontfamily='monospace')

margin = 0.2
x_lo = min(min(pxs),-0.12)-margin; x_hi = max(max(pxs),0.12)+margin
y_lo = -0.05; y_hi = max(pys)+0.15
z_lo = min(min(pzs),-0.12)-margin; z_hi = max(max(pzs),0.12)+margin
ax3d.set(xlim=(x_lo,x_hi), ylim=(y_lo,y_hi), zlim=(z_lo,z_hi))

# ─── Static wall ───
W,H=0.21,0.21
wx=np.array([[-W,-W,W,W],[-W,-W,W,W]]); wz=np.array([[-H,H,H,-H],[-H,H,H,-H]])
ax3d.plot_surface(wx, np.zeros((2,4)), wz, alpha=0.08, color=WALL, edgecolor=GRID, linewidth=0.5)

# Tags — coordinates from config/tag_config.txt
# outer ring (±0.21), middle ring (0.14/0), inner ring (±0.0465), center (0,0)
TAGS_XY = np.array([
    [-0.21, 0.21], [ 0.21, 0.21], [-0.21,-0.21], [ 0.21,-0.21],   # outer: 11,12,10,13
    [ 0.00, 0.14], [-0.14, 0.00], [ 0.14, 0.00], [ 0.00,-0.14],   # middle: 4,2,3,1
    [ 0.00, 0.0465],[ 0.0465,0.00],[-0.0465,0.00],[ 0.00,-0.0465],# inner: 9,8,7,6
    [ 0.00, 0.00],                                                  # center: 5
])
ax3d.scatter(TAGS_XY[:,0], np.zeros(len(TAGS_XY)), TAGS_XY[:,1],
             c=TAG, s=8, alpha=0.7, marker='s')

# Wall normal
q = ax3d.quiver(0,0,0, 0,0.08,0, color=NORM, alpha=0.5, linewidth=1.5,
                arrow_length_ratio=0.12)
ax3d.text(0, 0.09, 0, 'Zwall', color=NORM, fontsize=6, fontfamily='monospace', alpha=0.6)

# ─── Dynamic artists (blit targets) ───
traj_l, = ax3d.plot([],[],[], color=TRAJ, lw=1.2, alpha=0.7, solid_capstyle='round')
body_p, = ax3d.plot([],[],[], 'o', color=DRONE, ms=9, zorder=10)
arm_lines = [ax3d.plot([],[],[], color='#e0e0e0', lw=2, alpha=0.85, zorder=9)[0] for _ in range(4)]
motors   = [ax3d.plot([],[],[], 'o', color='#90a0b0', ms=4, zorder=10)[0] for _ in range(4)]
fwd_ar,  = ax3d.plot([],[],[], color=FWD, lw=3, zorder=11)
rgt_ar,  = ax3d.plot([],[],[], color=RIGHT, lw=2, zorder=10)
perp_l,  = ax3d.plot([],[],[], '--', color='#ffffff44', lw=0.8, zorder=2)

# HUD text (3D subplot overlay)
hud = ax3d.text2D(0.03, 0.97, '', transform=ax3d.transAxes, fontsize=8,
                  fontfamily='monospace', color=TEXT, verticalalignment='top',
                  bbox=dict(boxstyle='round,pad=0.4', facecolor='#000000cc', edgecolor=TEXT))

ax3d.view_init(elev=22, azim=-55)
fig.tight_layout()

# ─── Playback state ───
csv_idx = 0
frame_id = 1
t0 = None

def update_3d(d, pos, idx):
    """Update 3D artists for the given pose."""
    traj_l.set_data(pxs[:idx+1], pys[:idx+1])
    traj_l.set_3d_properties(pzs[:idx+1])
    body_p.set_data([pos[0]], [pos[1]])
    body_p.set_3d_properties([pos[2]])
    R_cw = d['R'].T

    a_len = 0.035
    ends = np.array([[a_len,0,a_len],[-a_len,0,a_len],[-a_len,0,-a_len],[a_len,0,-a_len]])
    for i, e in enumerate(ends):
        v = R_cw @ e; ep = pos + np.array([v[0], v[2], v[1]])
        arm_lines[i].set_data([pos[0], ep[0]], [pos[1], ep[1]])
        arm_lines[i].set_3d_properties([pos[2], ep[2]])
    for i, e in enumerate(ends):
        v = R_cw @ e; ep = pos + np.array([v[0], v[2], v[1]])
        motors[i].set_data([ep[0]], [ep[1]])
        motors[i].set_3d_properties([ep[2]])

    fl=0.05; fv=R_cw@np.array([0,0,fl]); rv=R_cw@np.array([fl,0,0])
    fp=np.array([fv[0],fv[2],fv[1]]); rp=np.array([rv[0],rv[2],rv[1]])
    fwd_ar.set_data([pos[0],pos[0]+fp[0]],[pos[1],pos[1]+fp[1]])
    fwd_ar.set_3d_properties([pos[2],pos[2]+fp[2]])
    rgt_ar.set_data([pos[0],pos[0]+rp[0]],[pos[1],pos[1]+rp[1]])
    rgt_ar.set_3d_properties([pos[2],pos[2]+rp[2]])

    perp_l.set_data([0,pos[0]],[0,pos[1]])
    perp_l.set_3d_properties([0,pos[2]])

    st = TRACK; sl = '◉ TRACK'
    if d['dist'] <= 0:
        st = LOST; sl = '◉ LOST'
    hud.set_text(
        f'{sl}\n'
        f'⟡ DIST  {pos[1]:.2f} m\n'
        f'◈ POS   {pos[0]:+.2f}  {pos[2]:+.2f}\n'
        f'⊞ TAGS  {d["tags"]}'
    )
    hud.set_color(st)

def init_anim():
    return (traj_l, body_p, fwd_ar, rgt_ar, perp_l, hud) + tuple(arm_lines) + tuple(motors)

def animate(_):
    global csv_idx, frame_id, t0
    # Read video frame
    ret, frame = cap.read()
    if not ret:
        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
        csv_idx = 0; frame_id = 1
        ret, frame = cap.read()
        if not ret: return init_anim()
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    img_disp.set_data(rgb)

    # Match CSV
    hit = False
    while csv_idx < N and rows[csv_idx]['fid'] <= frame_id:
        d_last, p_last, last_idx = rows[csv_idx], poses[csv_idx], csv_idx
        csv_idx += 1; hit = True
    if hit:
        update_3d(d_last, p_last, last_idx)

    fid_text.set_text(f'▶ FRAME {frame_id}')
    fid_text.set_color(TRACK if hit else LOST)
    frame_id += 1

    return (img_disp, fid_text, traj_l, body_p, fwd_ar, rgt_ar, perp_l, hud,
            *arm_lines, *motors)

ani = FuncAnimation(fig, animate, interval=int(1000/fps), blit=False,
                    cache_frame_data=False)
plt.show()
cap.release()
