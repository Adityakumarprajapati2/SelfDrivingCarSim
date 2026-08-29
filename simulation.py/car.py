import math

class AutonomousCar:
    def __init__(self, start_x, start_y, angle=0.4):
        self.x = float(start_x)
        self.y = float(start_y)
        self.angle = float(angle)  
        self.speed = 2.0  # Starts out gently
        self.min_speed = 1.5
        self.max_speed = 7.5  # Increased top speed for straight sections
        self.wheelbase = 32.0
        self.max_steering_angle = 0.6  
        self.radius = 14.0  
        
        # 30 Dense sensor rays
        self.sensor_angles = [int(-100 + i * (200 / 29)) for i in range(30)]
        self.sensor_distances = [300.0] * len(self.sensor_angles)
        self.max_ray_len = 300.0  
        self.target_look_point = (self.x, self.y)

    def update_physics(self, steering_command, target_speed, delta_time=1.0):
        # Clip steering limits safely
        if steering_command > self.max_steering_angle: 
            steering_command = self.max_steering_angle
        elif steering_command < -self.max_steering_angle: 
            steering_command = -self.max_steering_angle
            
        # Smoothly interpolate current speed toward the target speed (simulating braking/acceleration momentum)
        speed_error = target_speed - self.speed
        self.speed += speed_error * 0.12  # Acceleration/Braking responsiveness factor
        self.speed = max(self.min_speed, min(self.max_speed, self.speed))
        
        self.x += self.speed * math.cos(self.angle) * delta_time
        self.y += self.speed * math.sin(self.angle) * delta_time
        self.angle += (self.speed / self.wheelbase) * math.sin(steering_command) * delta_time

    def compute_raycasts(self, inner_walls, outer_walls, obstacles):
        for idx, alpha in enumerate(self.sensor_angles):
            ray_angle = self.angle + math.radians(alpha)
            ray_dir_x = math.cos(ray_angle)
            ray_dir_y = math.sin(ray_angle)
            closest_dist = self.max_ray_len
            
            for obs in obstacles:
                obs_x, obs_y, obs_radius = float(obs[0]), float(obs[1]), float(obs[2])
                dx = obs_x - self.x
                dy = obs_y - self.y
                projection = dx * ray_dir_x + dy * ray_dir_y
                if projection > 0:
                    perp_dist = math.hypot(dx - projection * ray_dir_x, dy - projection * ray_dir_y)
                    if perp_dist < obs_radius:
                        intersect_dist = projection - math.sqrt(max(0.0, obs_radius**2 - perp_dist**2))
                        if 0 <= intersect_dist < closest_dist:
                            closest_dist = intersect_dist
                            
            for wall_list in [inner_walls, outer_walls]:
                for i in range(len(wall_list)):
                    w1 = wall_list[i]
                    w2 = wall_list[(i + 1) % len(wall_list)]
                    
                    x1, y1 = self.x, self.y
                    x2, y2 = self.x + ray_dir_x, self.y + ray_dir_y
                    x3, y3 = float(w1[0]), float(w1[1])
                    x4, y4 = float(w2[0]), float(w2[1])
                    
                    den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
                    if abs(den) > 1e-5:
                        t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den
                        u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / den
                        if t >= 0 and 0 <= u <= 1:
                            if t < closest_dist:
                                closest_dist = t
                                
            self.sensor_distances[idx] = closest_dist
