import pygame
import numpy as np
import sys
import math
from config import *
from car import AutonomousCar

# Initialize Window Context
pygame.init()
pygame.font.init()
screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
pygame.display.set_caption("Autonomous Vehicle Simulation Modules")
clock = pygame.time.Clock()
FONT = pygame.font.SysFont("Arial", 16)
TITLE_FONT = pygame.font.SysFont("Arial", 14, bold=True)

def main():
    path_nodes, inner_walls, outer_walls = generate_macro_circuit()
    obstacles = []  
    
    start_x, start_y = float(path_nodes[0][0]), float(path_nodes[0][1])
    car = AutonomousCar(start_x, start_y, angle=0.4)
    total_hits = 0
    active_tool = "OBSTACLE"  
    # INTERACTIVE CAMERA ZOOM VARIABLE PARAMETERS
    camera_zoom = 1.0  # 1.0 is default standard size zoom scale context


    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
                
            elif event.type == pygame.MOUSEBUTTONDOWN:
                mx, my = pygame.mouse.get_pos()
                
                # Dynamic mouse scroll listener mapping to track zoom parameters bounds
                if event.button == 4:    # Scroll Up: Zoom In closely
                    camera_zoom = min(2.5, camera_zoom + 0.05)
                elif event.button == 5:  # Scroll Down: Zoom Out broadly
                    camera_zoom = max(0.3, camera_zoom - 0.05)
                    
                elif event.button == 1:  # Left Click down matrix operations
                    if mx > SCREEN_WIDTH - 220:
                        if 20 <= my <= 60: active_tool = "OBSTACLE"
                        elif 70 <= my <= 110: obstacles.clear()
                        elif 120 <= my <= 160: 
                            car = AutonomousCar(start_x, start_y, angle=0.4)
                            total_hits = 0
                    else:
                        # Convert localized layout coordinates based on live scale transformation multipliers
                        cam_x = car.x - (RENDER_WIDTH / 2) / camera_zoom
                        cam_y = car.y - (SCREEN_HEIGHT / 2) / camera_zoom
                        world_click_x = (mx / camera_zoom) + cam_x
                        world_click_y = (my / camera_zoom) + cam_y
                        if active_tool == "OBSTACLE":
                            obstacles.append((float(world_click_x), float(world_click_y), 25.0))

        # Keyboard secondary alternative shortcuts mapping selectors loop
        keys = pygame.key.get_pressed()
        if keys[pygame.K_EQUALS] or keys[pygame.K_KP_PLUS]:   # "+" key: Zoom in
            camera_zoom = min(2.5, camera_zoom + 0.02)
        if keys[pygame.K_MINUS] or keys[pygame.K_KP_MINUS]:  # "-" key: Zoom out
            camera_zoom = max(0.3, camera_zoom - 0.02)
        car.compute_raycasts(inner_walls, outer_walls, obstacles)
        
        # DYNAMIC SPEED SYSTEM CONTROL
        # Gather the forward-looking rays (central 6 sensors out of 20)
        forward_sensor_readings = car.sensor_distances[7:13]
        min_forward_clearance = min(forward_sensor_readings)
        
        # Calculate ideal target speed directly proportional to clear track ahead
        # If open road ahead > 200px, push engine to max speed. If blocked, drop speed.
        if min_forward_clearance > 220.0:
            target_speed = car.max_speed
        elif min_forward_clearance < 90.0:
            target_speed = car.min_speed  # Heavy braking for obstacles/tight corners
        else:
            # Linear scaling curve for smooth deceleration transitions
            target_speed = car.min_speed + ((min_forward_clearance - 90.0) / 130.0) * (car.max_speed - car.min_speed)

        # Dynamic Path Look-Ahead scaled directly by current car velocity
        look_ahead_distance = (80.0 + (car.speed * 8.0))
        
        car_idx = 0
        min_distance = float('inf')
        for idx, pt in enumerate(path_nodes):
            d = math.hypot(float(pt[0]) - car.x, float(pt[1]) - car.y)
            if d < min_distance:
                min_distance = d
                car_idx = idx
                
        target_idx = car_idx
        while True:
            target_pt = path_nodes[target_idx % len(path_nodes)]
            dist_to_target = math.hypot(float(target_pt[0]) - car.x, float(target_pt[1]) - car.y)
            if dist_to_target >= look_ahead_distance:
                break
            target_idx += 1
            if target_idx - car_idx > len(path_nodes): break
            
        target_pt = path_nodes[target_idx % len(path_nodes)]
        target_world_node_x = float(target_pt[0])
        target_world_node_y = float(target_pt[1])
        
        for obs in obstacles:
            obs_x, obs_y = float(obs[0]), float(obs[1])
            if math.hypot(target_world_node_x - obs_x, target_world_node_y - obs_y) < 55.0:
                tangent_vec_x = target_world_node_x - car.x
                tangent_vec_y = target_world_node_y - car.y
                t_norm = math.hypot(tangent_vec_x, tangent_vec_y)
                if t_norm > 0:
                    # 1. Measure the total space on the left 10 sensors vs the right 10 sensors
                    left_space = sum(car.sensor_distances[0:10])
                    right_space = sum(car.sensor_distances[10:20])
                    
                    # 2. Get the base perpendicular vector
                    perp_x = -tangent_vec_y / t_norm
                    perp_y = tangent_vec_x / t_norm
                    
                    # 3. CHOOSE DIRECTION DYNAMICALLY:
                    # If left side has more space, keep the positive left vector multiplication.
                    # If right side has more space, multiply by -1.0 to flip it completely to the right lane!
                    if left_space >= right_space:
                        target_world_node_x += perp_x * 75.0
                        target_world_node_y += perp_y * 75.0
                    else:
                        target_world_node_x -= perp_x * 75.0
                        target_world_node_y -= perp_y * 75.0
                    break

        car.target_look_point = (target_world_node_x, target_world_node_y)

        dx = target_world_node_x - car.x
        dy = target_world_node_y - car.y
        
        cos_a = math.cos(-car.angle)
        sin_a = math.sin(-car.angle)
        local_y = dx * sin_a + dy * cos_a
        
        dist_sq = dx**2 + dy**2
        steering_output = (2.0 * local_y / dist_sq) * car.wheelbase if dist_sq > 0 else 0.0
        
        # Extra steering braking rule: If wheels are turned sharply, cut speed throttle manually
        if abs(steering_output) > 0.35:
            target_speed = min(target_speed, car.min_speed * 1.5)
            
        car.update_physics(steering_output, target_speed)

        has_collided = False
        for obs in obstacles:
            obs_x, obs_y, obs_r = float(obs[0]), float(obs[1]), float(obs[2])
            if math.hypot(car.x - obs_x, car.y - obs_y) < (car.radius + obs_r - 5):
                has_collided = True
                break
        if not has_collided:
            for wall_list in [inner_walls, outer_walls]:
                for i in range(len(wall_list)):
                    w1 = wall_list[i]
                    w2 = wall_list[(i + 1) % len(wall_list)]
                    lx, ly = float(w2[0]) - float(w1[0]), float(w2[1]) - float(w1[1])
                    cx, cy = car.x - float(w1[0]), car.y - float(w1[1])
                    den = (lx**2 + ly**2) + 1e-5
                    t = (cx * lx + cy * ly) / den
                    if t < 0.0: t = 0.0
                    if t > 1.0: t = 1.0
                    closest_pt_x = float(w1[0]) + t * lx
                    closest_pt_y = float(w1[1]) + t * ly
                    if math.hypot(car.x - closest_pt_x, car.y - closest_pt_y) < car.radius:
                        has_collided = True
                        break
                if has_collided: break
                    
        if has_collided:
            total_hits += 1
            car = AutonomousCar(start_x, start_y, angle=0.4)

        screen.fill(COLOR_BG)
        cam_x = car.x - (RENDER_WIDTH / 2) / camera_zoom
        cam_y = car.y - (SCREEN_HEIGHT / 2) / camera_zoom

      # Render Asphalt track footprint loops boundaries with dynamic zoom scaling operations
        for i in range(len(inner_walls)):
            w1, w2 = inner_walls[i], inner_walls[(i+1)%len(inner_walls)]
            w3, w4 = outer_walls[i], outer_walls[(i+1)%len(outer_walls)]
            
            p_in1 = (int((w1[0] - cam_x) * camera_zoom), int((w1[1] - cam_y) * camera_zoom))
            p_in2 = (int((w2[0] - cam_x) * camera_zoom), int((w2[1] - cam_y) * camera_zoom))
            p_out1 = (int((w3[0] - cam_x) * camera_zoom), int((w3[1] - cam_y) * camera_zoom))
            p_out2 = (int((w4[0] - cam_x) * camera_zoom), int((w4[1] - cam_y) * camera_zoom))
            pygame.draw.line(screen, COLOR_WALL, p_in1, p_in2, max(1, int(2 * camera_zoom)))
            pygame.draw.line(screen, COLOR_WALL, p_out1, p_out2, max(1, int(2 * camera_zoom)))

        for obs in obstacles:
            ox = int((obs[0] - cam_x) * camera_zoom)
            oy = int((obs[1] - cam_y) * camera_zoom)
            orad = int(obs[2] * camera_zoom)
            if orad > 0:
                pygame.draw.circle(screen, COLOR_OBSTACLE, (ox, oy), orad)
                pygame.draw.circle(screen, (150, 30, 30), (ox, oy), orad, max(1, int(2 * camera_zoom)))

        wx = int((car.target_look_point[0] - cam_x) * camera_zoom)
        wy = int((car.target_look_point[1] - cam_y) * camera_zoom)
        pygame.draw.circle(screen, COLOR_WAYPOINT, (wx, wy), max(2, int(6 * camera_zoom)))

        for idx, alpha in enumerate(car.sensor_angles):
            ray_angle = car.angle + np.radians(alpha)
            d = car.sensor_distances[idx]
            end_x = car.x + np.cos(ray_angle) * d
            end_y = car.y + np.sin(ray_angle) * d

            cx_scr = int((car.x - cam_x) * camera_zoom)
            cy_scr = int((car.y - cam_y) * camera_zoom)
            ex_scr = int((end_x - cam_x) * camera_zoom)
            ey_scr = int((end_y - cam_y) * camera_zoom)
            pygame.draw.line(screen, (240, 200, 50, 100), (cx_scr, cy_scr), (ex_scr, ey_scr), 1)
# Draw Active Vehicle scaled boundaries surface poly bounds footprint
        base_w, base_h = int(44 * camera_zoom), int(24 * camera_zoom)
        if base_w > 0 and base_h > 0:
            car_surface = pygame.Surface((base_w, base_h), pygame.SRCALPHA)
            pygame.draw.rect(car_surface, COLOR_CAR, (0, 0, base_w, base_h), border_radius=int(4 * camera_zoom))
            pygame.draw.rect(car_surface, (255, 255, 255), (int(32 * camera_zoom), int(4 * camera_zoom), int(8 * camera_zoom), int(16 * camera_zoom)))
            rotated_car = pygame.transform.rotate(car_surface, -np.degrees(car.angle))
            new_rect = rotated_car.get_rect(center=(int((car.x - cam_x) * camera_zoom), int((car.y - cam_y) * camera_zoom)))
            screen.blit(rotated_car, new_rect.topleft)
       # FIXED SIDE INTERFACE UI BLOCK PANEL (Stays anchored, unaffected by track camera scale zoom metrics) 
        ui_panel_rect = pygame.Rect(SCREEN_WIDTH - 220, 0, 220, SCREEN_HEIGHT)
        pygame.draw.rect(screen, COLOR_UI_BG, ui_panel_rect)
        pygame.draw.line(screen, COLOR_WALL, (SCREEN_WIDTH - 220, 0), (SCREEN_WIDTH - 220, SCREEN_HEIGHT), 2)

        btn_obs = pygame.Rect(SCREEN_WIDTH - 200, 20, 180, 40)
        btn_clr = pygame.Rect(SCREEN_WIDTH - 200, 70, 180, 40)
        btn_rst = pygame.Rect(SCREEN_WIDTH - 200, 120, 180, 40)
        pygame.draw.rect(screen, (50, 60, 80) if active_tool == "OBSTACLE" else (38, 44, 58), btn_obs, border_radius=6)
        pygame.draw.rect(screen, (180, 50, 50), btn_clr, border_radius=6)
        pygame.draw.rect(screen, (40, 50, 68), btn_rst, border_radius=6)

        screen.blit(FONT.render("Tool: Place Obstacles", True, COLOR_TEXT), (SCREEN_WIDTH - 180, 30))
        screen.blit(FONT.render("Clear All Obstacles", True, COLOR_TEXT), (SCREEN_WIDTH - 180, 80))
        screen.blit(FONT.render("Reset Car Data", True, COLOR_TEXT), (SCREEN_WIDTH - 180, 130))

        screen.blit(FONT.render(f"Velocity: {car.speed:.1f} px/f", True, COLOR_TEXT), (SCREEN_WIDTH - 200, 190))
        screen.blit(FONT.render(f"Crash Counter: {total_hits}", True, (255, 100, 100) if total_hits > 0 else COLOR_TEXT), (SCREEN_WIDTH - 200, 220))
        screen.blit(FONT.render(f"Viewport Zoom: {camera_zoom:.2f}x", True, (150, 220, 255)), (SCREEN_WIDTH - 200, 280))
        screen.blit(FONT.render("Track Size: 2,500px Loop", True, COLOR_TEXT), (SCREEN_WIDTH - 200, 250))

        brain_box_y = 300
        screen.blit(TITLE_FONT.render("COMPACT CONTROLLER MATRIX MAP", True, (150, 170, 200)), (SCREEN_WIDTH - 210, brain_box_y))
        
        input_layer_y = [brain_box_y + 35 + i * 9 for i in range(20)]
        hidden_layer_y = [brain_box_y + 75 + i * 30 for i in range(4)]
        output_layer_y = [brain_box_y + 105 + i * 50 for i in range(2)]
        
        for ix in input_layer_y:
            for hx in hidden_layer_y:

                pygame.draw.line(screen, (55, 65, 80), (SCREEN_WIDTH - 170, ix), (SCREEN_WIDTH - 110, hx), 1)
        for hx in hidden_layer_y:
            for ox in output_layer_y:
                pygame.draw.line(screen, (55, 65, 80), (SCREEN_WIDTH - 110, hx), (SCREEN_WIDTH - 50, ox), 1)

        for idx, y_pos in enumerate(input_layer_y):
            normalized_activation = (car.max_ray_len - car.sensor_distances[idx]) / car.max_ray_len
            intensity = int(normalized_activation * 255)
            pygame.draw.circle(screen, (intensity, 220 if intensity > 50 else 100, intensity), (SCREEN_WIDTH - 170, y_pos), 3)

        for y_pos in hidden_layer_y:
            pygame.draw.circle(screen, (190, 190, 50), (SCREEN_WIDTH - 110, y_pos), 5)

        steer_intensity = int(abs(steering_output / car.max_steering_angle) * 255)
        pygame.draw.circle(screen, (steer_intensity, 100, 50) if steering_output > 0 else (50, 100, steer_intensity), (SCREEN_WIDTH - 50, output_layer_y[0]), 6)
        pygame.draw.circle(screen, (50, 220, 100) if car.speed > 3.0 else (220, 100, 50), (SCREEN_WIDTH - 50, output_layer_y[1]), 6)


        screen.blit(FONT.render("Sensors", True, COLOR_TEXT), (SCREEN_WIDTH - 195, brain_box_y + 130))
        screen.blit(FONT.render("Steer/Vel", True, COLOR_TEXT), (SCREEN_WIDTH - 70, brain_box_y + 130))
        pygame.display.flip()
        clock.tick(60)
if __name__ == "__main__":
    main()