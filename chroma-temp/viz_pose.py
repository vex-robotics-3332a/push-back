import pygame
import sys
import math
import re

# Constants
WIDTH, HEIGHT = 1000, 800
SCALE = 20  # Pixels per unit
OFFSET_X, OFFSET_Y = 100, 400
STICK_LENGTH = 15
DOT_RADIUS = 3
BG_COLOR = (30, 30, 30)
GRID_COLOR = (50, 50, 50)
DOT_COLOR = (0, 255, 255)
STICK_COLOR = (255, 100, 100)
TEXT_COLOR = (200, 200, 200)

def parse_data(filename):
    points = []
    bezier_path = []
    
    # Regex to match format: (x, y)ang: angle
    point_pattern = re.compile(r'\(([^,]+),\s*([^)]+)\)ang:\s*([^\s]+)')
    
    # Regex to match Bezier format: Bezier((x1, y1), (x2, y2), (x3, y3), (x4, y4))
    bezier_pattern = re.compile(r'Bezier\(\(([^,]+),\s*([^)]+)\),\s*\(([^,]+),\s*([^)]+)\),\s*\(([^,]+),\s*([^)]+)\),\s*\(([^,]+),\s*([^)]+)\)\)')
    
    # Regex for Stanley debug info
    ckv_pattern = re.compile(r'c/kv:\s*([^\s]+)')
    rely_pattern = re.compile(r'rel_vec\.y:\s*([^\s]+)')

    temp_ckv = None
    temp_rely = None

    with open(filename, 'r') as f:
        for line in f:
            # Check for Bezier first
            b_match = bezier_pattern.search(line)
            if b_match:
                try:
                    # Extract control points
                    p0 = (float(b_match.group(1)), float(b_match.group(2)))
                    p1 = (float(b_match.group(3)), float(b_match.group(4)))
                    p2 = (float(b_match.group(5)), float(b_match.group(6)))
                    p3 = (float(b_match.group(7)), float(b_match.group(8)))
                    
                    # Generate points along the curve
                    steps = 100
                    for i in range(steps + 1):
                        t = i / steps
                        x = (1 - t)**3 * p0[0] + 3 * (1 - t)**2 * t * p1[0] + 3 * (1 - t) * t**2 * p2[0] + t**3 * p3[0]
                        y = (1 - t)**3 * p0[1] + 3 * (1 - t)**2 * t * p1[1] + 3 * (1 - t) * t**2 * p2[1] + t**3 * p3[1]
                        bezier_path.append((x, y))
                except ValueError:
                    print(f"Failed to parse bezier line: {line}")
                    continue
                continue
            
            # Check for Stanley info
            ckv_match = ckv_pattern.search(line)
            if ckv_match:
                try:
                    temp_ckv = float(ckv_match.group(1))
                except ValueError: pass
                continue

            rely_match = rely_pattern.search(line)
            if rely_match:
                try:
                    temp_rely = float(rely_match.group(1))
                except ValueError: pass
                continue

            # Check for Points
            match = point_pattern.search(line)
            if match:
                try:
                    x = float(match.group(1))
                    y = float(match.group(2))
                    angle = float(match.group(3))
                    
                    point_data = {'x': x, 'y': y, 'angle': angle}
                    if temp_ckv is not None and temp_rely is not None:
                        point_data['ckv'] = temp_ckv
                        point_data['rely'] = temp_rely
                        # Reset temps
                        temp_ckv = None
                        temp_rely = None
                        
                    points.append(point_data)
                except ValueError:
                    continue
    return points, bezier_path

# Global camera offset and zoom
camera_x = 0
camera_y = 0
zoom = 1.0
dragging = False
last_mouse_pos = (0, 0)

def world_to_screen(x, y):
    # Apply zoom and camera offset
    # 1. Translate to center relative to camera
    # 2. Scale by zoom
    # 3. Translate to screen center (WIDTH/2, HEIGHT/2)
    
    screen_x = int(WIDTH/2 + (x * SCALE + camera_x) * zoom)
    screen_y = int(HEIGHT/2 - (y * SCALE + camera_y) * zoom)
    return screen_x, screen_y

def main():
    global camera_x, camera_y, zoom, dragging, last_mouse_pos
    
    if len(sys.argv) < 2:
        print("Usage: python3 viz_pose.py <path_to_terminal_log>")
        return

    points, bezier_path = parse_data(sys.argv[1])
    if not points and not bezier_path:
        print("No valid data points or bezier curve found.")
        return

    # Center camera on the first point initially
    if points:
        camera_x = -points[0]['x'] * SCALE
        camera_y = -points[0]['y'] * SCALE
    elif bezier_path:
        camera_x = -bezier_path[0][0] * SCALE
        camera_y = -bezier_path[0][1] * SCALE

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Robot Pose Visualization (Scroll to Zoom, Click+Drag to Pan)")
    font = pygame.font.SysFont('Arial', 12)
    clock = pygame.time.Clock()

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            
            # Zoom with scroll wheel
            elif event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 4 or event.button == 5:
                    mx, my = event.pos
                    old_zoom = zoom
                    
                    if event.button == 4: # Scroll Up (Zoom In)
                        zoom *= 1.1
                    elif event.button == 5: # Scroll Down (Zoom Out)
                        zoom /= 1.1
                    
                    # Adjust camera to zoom towards mouse
                    # Formula derived from keeping world point under mouse stationary:
                    # cx_new = cx_old + (mouse_x - WIDTH/2) * (1/new_zoom - 1/old_zoom)
                    # cy_new = cy_old + (HEIGHT/2 - mouse_y) * (1/new_zoom - 1/old_zoom)
                    
                    camera_x += (mx - WIDTH/2) * (1/zoom - 1/old_zoom)
                    camera_y += (HEIGHT/2 - my) * (1/zoom - 1/old_zoom)

                elif event.button == 1: # Left Click (Start Drag)
                    dragging = True
                    last_mouse_pos = event.pos
            
            elif event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1:
                    dragging = False
            
            elif event.type == pygame.MOUSEMOTION:
                if dragging:
                    dx = event.pos[0] - last_mouse_pos[0]
                    dy = event.pos[1] - last_mouse_pos[1]
                    # Adjust camera position (inverted because moving camera vs moving world)
                    # When we drag right (+dx), we want the world to move right, so camera moves "left" relative to world logic?
                    # Actually, if we add to camera_x, world moves right.
                    camera_x += dx / zoom
                    camera_y -= dy / zoom # Pygame Y is inverted
                    last_mouse_pos = event.pos

        screen.fill(BG_COLOR)

        # Draw Grid (Dynamic)
        # Calculate visible range or just draw a large enough grid centered on 0,0
        # Drawing relative to screen center
        
        # Origin
        ox, oy = world_to_screen(0, 0)
        
        # Draw axes
        pygame.draw.line(screen, (100, 100, 100), (0, oy), (WIDTH, oy)) # X axis
        pygame.draw.line(screen, (100, 100, 100), (ox, 0), (ox, HEIGHT)) # Y axis

        # Draw Bezier Path
        if len(bezier_path) > 1:
            screen_bezier = [world_to_screen(bx, by) for bx, by in bezier_path]
            pygame.draw.lines(screen, (0, 255, 0), False, screen_bezier, 2)

        for i, p in enumerate(points):
            sx, sy = world_to_screen(p['x'], p['y'])
            
            # Skip if way off screen
            if sx < -50 or sx > WIDTH + 50 or sy < -50 or sy > HEIGHT + 50:
                continue
            
            # Draw Dot
            radius = max(1, int(DOT_RADIUS * zoom))
            pygame.draw.circle(screen, DOT_COLOR, (sx, sy), radius)
            
            # Draw Angle Stick
            rad = math.radians(p['angle'])
            stick_len = STICK_LENGTH * zoom
            end_x = sx + stick_len * math.cos(rad)
            end_y = sy - stick_len * math.sin(rad)
            
            pygame.draw.line(screen, STICK_COLOR, (sx, sy), (end_x, end_y), max(1, int(2 * zoom)))

            # Draw Stanley Visualization if available
            if 'ckv' in p and 'rely' in p:
                ckv = p['ckv']
                rely = p['rely']
                
                # Calculate correction angle (atan2(rel_vec.y, c/kv))
                # Note: rely is positive to the "left" in standard math, but negative means right turn.
                # In code: heading_to_path = degrees(atan2(rely, ckv))
                correction_rad = math.atan2(rely, ckv)
                correction_deg = math.degrees(correction_rad)

                # Recover path heading
                # logged_angle = path_heading + correction_deg
                path_heading_deg = p['angle'] - correction_deg
                path_rad = math.radians(path_heading_deg)

                # 1. Draw Lookahead Vector (c/kv) along path heading (Greenish)
                # Scale this vector for visibility? Or use real units?
                # Using real units * scale
                lk_len = ckv * SCALE * zoom
                lk_x = sx + lk_len * math.cos(path_rad)
                lk_y = sy - lk_len * math.sin(path_rad) # Inverted Y
                pygame.draw.line(screen, (0, 200, 100), (sx, sy), (lk_x, lk_y), max(1, int(1 * zoom)))

                # 2. Draw Cross-Track Error Vector (rel_vec.y) perpendicular to path heading (Reddish)
                # Perpendicular direction: path_heading + 90 deg
                perp_rad = path_rad + math.pi/2
                # Length is magnitude of rely. 
                # Direction: if rely is positive, it goes +90. If negative, it goes +90 * -1? 
                # Actually vector addition: we want the vector (rely) along the perpendicular axis.
                ct_len = rely * SCALE * zoom
                
                # The tip of the Cross-Track vector starts from the tip of the Lookahead vector?
                # Stanley: correction is angle of the sum of these vectors.
                # So we can draw them tip-to-tail to form the triangle.
                
                # Draw c/kv first (from robot)
                # Then draw rely (from tip of c/kv)
                ct_end_x = lk_x + ct_len * math.cos(perp_rad)
                ct_end_y = lk_y - ct_len * math.sin(perp_rad)
                
                pygame.draw.line(screen, (255, 50, 50), (lk_x, lk_y), (ct_end_x, ct_end_y), max(1, int(1 * zoom)))
                
                # Draw Resultant (should align with stick) (Yellowish)
                pygame.draw.line(screen, (200, 200, 50), (sx, sy), (ct_end_x, ct_end_y), max(1, int(1 * zoom)))


            # Draw labels for first and last
            if i == 0 or i == len(points) - 1:
                label = f"({p['x']:.1f},{p['y']:.1f})"
                text = font.render(label, True, TEXT_COLOR)
                screen.blit(text, (sx + 5, sy + 5))

        # UI Instructions
        info_text = font.render(f"Zoom: {zoom:.2f} | Pan: ({camera_x:.1f}, {camera_y:.1f})", True, (150, 150, 150))
        screen.blit(info_text, (10, 10))

        pygame.display.flip()
        clock.tick(30)

    pygame.quit()

if __name__ == "__main__":
    main()
