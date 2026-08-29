import math

# Maximized Display Screen Window Metrics
SCREEN_WIDTH, SCREEN_HEIGHT = 1200, 800
RENDER_WIDTH = SCREEN_WIDTH - 220

# Interface Color Palette Definitions
COLOR_BG = (20, 24, 30)
COLOR_TRACK = (45, 52, 64)
COLOR_WALL = (220, 225, 235)  
COLOR_CAR = (0, 180, 255)
COLOR_OBSTACLE = (255, 70, 70)
COLOR_WAYPOINT = (0, 255, 150)
COLOR_UI_BG = (30, 36, 48)
COLOR_TEXT = (230, 235, 245)

def smooth_track_points(points, iterations=4):
    """Applies a Chaikin smoothing algorithm to round off sharp polygonal corners into perfect curves."""
    current_pts = list(points)
    for _ in range(iterations):
        smoothed = []
        num_pts = len(current_pts)
        for i in range(num_pts):
            p1 = current_pts[i]
            p2 = current_pts[(i + 1) % num_pts]
            q = (0.75 * p1[0] + 0.25 * p2[0], 0.75 * p1[1] + 0.25 * p2[1])
            r = (0.25 * p1[0] + 0.75 * p2[0], 0.25 * p1[1] + 0.75 * p2[1])
            smoothed.append(q)
            smoothed.append(r)
        current_pts = smoothed
    return current_pts

def generate_macro_circuit():
    """Generates a compact, highly optimized 2500px circuit track loop without any line overlaps."""
    center_nodes = [
        (400.0, 350.0), (800.0, 250.0), (1300.0, 450.0), (1700.0, 250.0), 
        (2100.0, 500.0), (2500.0, 400.0), (2800.0, 750.0), (2600.0, 1200.0),
        (2100.0, 1400.0), (1600.0, 1100.0), (1100.0, 1450.0), (700.0, 1100.0),
        (300.0, 1300.0), (150.0, 800.0)
    ]
    
    dense_waypoints = smooth_track_points(center_nodes, iterations=4)
    inner_walls = []
    outer_walls = []
    track_width = 170.0  
    
    num_pts = len(dense_waypoints)
    for i in range(num_pts):
        x1, y1 = dense_waypoints[i]
        x2, y2 = dense_waypoints[(i + 1) % num_pts]
        
        dx = x2 - x1
        dy = y2 - y1
        norm = math.hypot(dx, dy)
        if norm == 0: norm = 1.0
        
        forward_x = dx / norm
        forward_y = dy / norm
        perp_x = -forward_y
        perp_y = forward_x
        
        inner_walls.append((x1 + perp_x * (track_width / 2.0), y1 + perp_y * (track_width / 2.0)))
        outer_walls.append((x1 - perp_x * (track_width / 2.0), y1 - perp_y * (track_width / 2.0)))
        
    return dense_waypoints, inner_walls, outer_walls
