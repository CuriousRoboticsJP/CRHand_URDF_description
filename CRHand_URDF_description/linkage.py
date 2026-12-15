"""CR Hand actuator stroke to joint positions (closed linkages).

Six PQ12 linear actuators drive the hand: one per finger (index, middle,
ring, little), and two for the thumb (CM and MCP). Each actuator body swings
on a pin, so every actuator forms a closed linkage. URDF cannot describe
closed loops, so the URDF has a link for each actuator body, actuator rod and
finger coupler on a dependent joint, and this module gives every joint
position for a given stroke. The tables were measured on the Fusion model by
driving each actuator slider in 0.5 mm steps (stroke 0 = slider at -20 mm).

All strokes are in m (0.0 - 0.020). Angles are in rad, rod travel in m.

  finger:    stroke 0 -> 20 mm: MP 0 -> 90 deg, PIP 0 -> 90 deg (non-linear)
  thumb CM:  stroke 0 -> 20 mm: -3.1 -> 93.1 deg (Fusion joint value + 90 deg)
  thumb MCP: stroke 0 -> 20 mm: 35.9 -> 87.2 deg (Fusion joint value)
"""

import math

STROKE_MIN = 0.0    # m
STROKE_MAX = 0.020  # m

# stroke [mm], MP [deg], PIP [deg], coupler [deg], actuator swing [deg], rod [mm]
_FINGER = (
    (0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000),
    (0.5000, 2.8078, 5.5634, 4.2324, 0.4452, 0.5000),
    (1.0000, 5.5124, 10.4466, 8.1291, 0.8589, 1.0000),
    (1.5000, 8.1278, 14.8343, 11.7566, 1.2439, 1.5000),
    (2.0000, 10.6653, 18.8383, 15.1597, 1.6025, 2.0000),
    (2.5000, 13.1345, 22.5326, 18.3711, 1.9367, 2.5000),
    (3.0000, 15.5434, 25.9698, 21.4162, 2.2477, 3.0000),
    (3.5000, 17.8987, 29.1889, 24.3151, 2.5369, 3.5000),
    (4.0000, 20.2065, 32.2201, 27.0844, 2.8052, 4.0000),
    (4.5000, 22.4719, 35.0872, 29.7380, 3.0535, 4.5000),
    (5.0000, 24.6997, 37.8094, 32.2876, 3.2825, 5.0000),
    (5.5000, 26.8939, 40.4029, 34.7436, 3.4925, 5.5000),
    (6.0000, 29.0582, 42.8808, 37.1148, 3.6840, 6.0000),
    (6.5000, 31.1963, 45.2547, 39.4090, 3.8574, 6.5000),
    (7.0000, 33.3111, 47.5343, 41.6334, 4.0128, 7.0000),
    (7.5000, 35.4057, 49.7281, 43.7940, 4.1503, 7.5000),
    (8.0000, 37.4829, 51.8436, 45.8967, 4.2699, 8.0000),
    (8.5000, 39.5453, 53.8873, 47.9466, 4.3717, 8.5000),
    (9.0000, 41.5954, 55.8651, 49.9486, 4.4554, 9.0000),
    (9.5000, 43.6359, 57.7823, 51.9071, 4.5208, 9.5000),
    (10.0000, 45.6691, 59.6435, 53.8261, 4.5678, 10.0000),
    (10.5000, 47.6976, 61.4530, 55.7098, 4.5958, 10.5000),
    (11.0000, 49.7236, 63.2148, 57.5617, 4.6045, 11.0000),
    (11.5000, 51.7498, 64.9325, 59.3854, 4.5933, 11.5000),
    (12.0000, 53.7788, 66.6093, 61.1846, 4.5615, 12.0000),
    (12.5000, 55.8132, 68.2483, 62.9626, 4.5085, 12.5000),
    (13.0000, 57.8558, 69.8524, 64.7228, 4.4333, 13.0000),
    (13.5000, 59.9098, 71.4244, 66.4687, 4.3350, 13.5000),
    (14.0000, 61.9784, 72.9666, 68.2038, 4.2123, 14.0000),
    (14.5000, 64.0652, 74.4817, 69.9318, 4.0641, 14.5000),
    (15.0000, 66.1742, 75.9719, 71.6566, 3.8886, 15.0000),
    (15.5000, 68.3098, 77.4394, 73.3823, 3.6840, 15.5000),
    (16.0000, 70.4773, 78.8865, 75.1135, 3.4484, 16.0000),
    (16.5000, 72.6825, 80.3154, 76.8552, 3.1792, 16.5000),
    (17.0000, 74.9322, 81.7282, 78.6132, 2.8734, 17.0000),
    (17.5000, 77.2349, 83.1272, 80.3941, 2.5275, 17.5000),
    (18.0000, 79.6004, 84.5147, 82.2060, 2.1372, 18.0000),
    (18.5000, 82.0413, 85.8930, 84.0585, 1.6971, 18.5000),
    (19.0000, 84.5732, 87.2647, 85.9636, 1.2005, 19.0000),
    (19.5000, 87.2168, 88.6327, 87.9371, 0.6387, 19.5000),
    (20.0000, 90.0000, 90.0000, 90.0000, 0.0000, 20.0000),
)
# stroke [mm], CM [deg], actuator swing [deg], rod [mm]
_THUMB_CM = (
    (0.0000, -3.0868, -0.0000, -0.0000),
    (0.5000, 0.0000, 0.4855, 0.5000),
    (1.0000, 2.9521, 0.9332, 1.0000),
    (1.5000, 5.7900, 1.3472, 1.5000),
    (2.0000, 8.5299, 1.7308, 2.0000),
    (2.5000, 11.1850, 2.0865, 2.5000),
    (3.0000, 13.7661, 2.4162, 3.0000),
    (3.5000, 16.2823, 2.7216, 3.5000),
    (4.0000, 18.7414, 3.0040, 4.0000),
    (4.5000, 21.1499, 3.2644, 4.5000),
    (5.0000, 23.5139, 3.5038, 5.0000),
    (5.5000, 25.8384, 3.7228, 5.5000),
    (6.0000, 28.1280, 3.9219, 6.0000),
    (6.5000, 30.3870, 4.1016, 6.5000),
    (7.0000, 32.6192, 4.2620, 7.0000),
    (7.5000, 34.8282, 4.4034, 7.5000),
    (8.0000, 37.0173, 4.5259, 8.0000),
    (8.5000, 39.1895, 4.6294, 8.5000),
    (9.0000, 41.3481, 4.7138, 9.0000),
    (9.5000, 43.4958, 4.7789, 9.5000),
    (10.0000, 45.6356, 4.8245, 10.0000),
    (10.5000, 47.7704, 4.8501, 10.5000),
    (11.0000, 49.9029, 4.8553, 11.0000),
    (11.5000, 52.0362, 4.8394, 11.5000),
    (12.0000, 54.1733, 4.8019, 12.0000),
    (12.5000, 56.3173, 4.7418, 12.5000),
    (13.0000, 58.4717, 4.6582, 13.0000),
    (13.5000, 60.6400, 4.5499, 13.5000),
    (14.0000, 62.8262, 4.4157, 14.0000),
    (14.5000, 65.0348, 4.2541, 14.5000),
    (15.0000, 67.2705, 4.0631, 15.0000),
    (15.5000, 69.5389, 3.8408, 15.5000),
    (16.0000, 71.8465, 3.5847, 16.0000),
    (16.5000, 74.2008, 3.2918, 16.5000),
    (17.0000, 76.6107, 2.9584, 17.0000),
    (17.5000, 79.0873, 2.5804, 17.5000),
    (18.0000, 81.6442, 2.1521, 18.0000),
    (18.5000, 84.2986, 1.6667, 18.5000),
    (19.0000, 87.0735, 1.1153, 19.0000),
    (19.5000, 90.0000, 0.4855, 19.5000),
    (20.0000, 93.1225, -0.2397, 20.0000),
)
# stroke [mm], MCP [deg], actuator swing [deg], rod [mm]
_THUMB_MCP = (
    (0.0000, 35.8889, 0.0000, -0.0000),
    (0.5000, 36.9167, 1.0448, 0.5000),
    (1.0000, 37.9453, 2.0992, 1.0000),
    (1.5000, 38.9752, 3.1638, 1.5000),
    (2.0000, 40.0067, 4.2392, 2.0000),
    (2.5000, 41.0401, 5.3261, 2.5000),
    (3.0000, 42.0760, 6.4252, 3.0000),
    (3.5000, 43.1146, 7.5372, 3.5000),
    (4.0000, 44.1566, 8.6630, 4.0000),
    (4.5000, 45.2022, 9.8034, 4.5000),
    (5.0000, 46.2521, 10.9593, 5.0000),
    (5.5000, 47.3067, 12.1316, 5.5000),
    (6.0000, 48.3667, 13.3214, 6.0000),
    (6.5000, 49.4325, 14.5298, 6.5000),
    (7.0000, 50.5050, 15.7580, 7.0000),
    (7.5000, 51.5847, 17.0074, 7.5000),
    (8.0000, 52.6724, 18.2792, 8.0000),
    (8.5000, 53.7690, 19.5751, 8.5000),
    (9.0000, 54.8753, 20.8967, 9.0000),
    (9.5000, 55.9923, 22.2460, 9.5000),
    (10.0000, 57.1212, 23.6248, 10.0000),
    (10.5000, 58.2630, 25.0356, 10.5000),
    (11.0000, 59.4192, 26.4808, 11.0000),
    (11.5000, 60.5913, 27.9632, 11.5000),
    (12.0000, 61.7809, 29.4860, 12.0000),
    (12.5000, 62.9900, 31.0528, 12.5000),
    (13.0000, 64.2209, 32.6677, 13.0000),
    (13.5000, 65.4759, 34.3355, 13.5000),
    (14.0000, 66.7582, 36.0616, 14.0000),
    (14.5000, 68.0713, 37.8524, 14.5000),
    (15.0000, 69.4192, 39.7157, 15.0000),
    (15.5000, 70.8071, 41.6605, 15.5000),
    (16.0000, 72.2412, 43.6981, 16.0000),
    (16.5000, 73.7291, 45.8424, 16.5000),
    (17.0000, 75.2808, 48.1111, 17.0000),
    (17.5000, 76.9093, 50.5272, 17.5000),
    (18.0000, 78.6320, 53.1218, 18.0000),
    (18.5000, 80.4739, 55.9384, 18.5000),
    (19.0000, 82.4721, 59.0419, 19.0000),
    (19.5000, 84.6865, 62.5363, 19.5000),
    (20.0000, 87.2268, 66.6103, 20.0000),
)

FINGERS = ('index', 'middle', 'ring', 'little')
ACTUATORS = FINGERS + ('thumb_cm', 'thumb_mcp')

# URDF joint names driven by each actuator, in the column order of its table
FINGER_JOINTS = {
    'index': ('Revolute 20', 'Revolute 19'),
    'middle': ('Revolute 22', 'Revolute 21'),
    'ring': ('Revolute 24', 'Revolute 23'),
    'little': ('Revolute 26', 'Revolute 25'),
}
_JOINTS = {f: FINGER_JOINTS[f] + (f + '_coupler', f + '_actuator_swing', f + '_actuator_slide')
           for f in FINGERS}
_JOINTS['thumb_cm'] = ('Revolute 28', 'thumb_cm_actuator_swing', 'thumb_cm_actuator_slide')
_JOINTS['thumb_mcp'] = ('Revolute 27', 'thumb_mcp_actuator_swing', 'thumb_mcp_actuator_slide')
_TABLES = {f: _FINGER for f in FINGERS}
_TABLES['thumb_cm'] = _THUMB_CM
_TABLES['thumb_mcp'] = _THUMB_MCP

PASSIVE_REST = {  # spring rest positions [rad]
    'Revolute 29': math.radians(2.0),
    'Revolute 30': math.radians(4.0),
    'Revolute 31': math.radians(6.0),
}
HAND_JOINTS = tuple(j for a in ACTUATORS for j in _JOINTS[a][:(2 if a in FINGERS else 1)])
DEPENDENT_JOINTS = tuple(j for a in ACTUATORS for j in _JOINTS[a][(2 if a in FINGERS else 1):])
DRIVEN_JOINTS = HAND_JOINTS + DEPENDENT_JOINTS  # everything the actuators move


def _convert(name, value):
    """Table units (deg / mm) to URDF units (rad / m)."""
    return value * 1e-3 if name.endswith('_slide') else math.radians(value)


def _interp(table, col, s_mm):
    if s_mm <= table[0][0]:
        return table[0][col]
    if s_mm >= table[-1][0]:
        return table[-1][col]
    lo, hi = 0, len(table) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if table[mid][0] <= s_mm:
            lo = mid
        else:
            hi = mid
    a, b = table[lo], table[hi]
    t = (s_mm - a[0]) / (b[0] - a[0])
    return a[col] + t * (b[col] - a[col])


def actuator_joint_positions(actuator, stroke):
    """Joint positions {URDF joint name: value} that one actuator sets at a stroke [m]."""
    table, names = _TABLES[actuator], _JOINTS[actuator]
    s_mm = stroke * 1e3
    return {n: _convert(n, _interp(table, i + 1, s_mm)) for i, n in enumerate(names)}


def stroke_to_angles(stroke, actuator='index'):
    """Main joint angle(s) in rad: (MP, PIP) for a finger, a 1-tuple for a thumb actuator."""
    q = actuator_joint_positions(actuator, stroke)
    n = 2 if actuator in FINGERS else 1
    return tuple(q[j] for j in _JOINTS[actuator][:n])


def hand_joint_positions(strokes, passive=None):
    """All joint positions for actuator strokes {actuator: stroke [m]} (missing = 0)."""
    out = {}
    for a in ACTUATORS:
        out.update(actuator_joint_positions(a, strokes.get(a, 0.0)))
    out.update(PASSIVE_REST)
    out.update(passive or {})
    return out
