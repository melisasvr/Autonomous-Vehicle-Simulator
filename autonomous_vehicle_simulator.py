"""
Lightweight 2D Autonomous Vehicle Simulator
A more realistic, daytime self-driving car simulation
"""

import pygame
import numpy as np
import math
from dataclasses import dataclass
from typing import List, Tuple, Optional
import heapq

# Initialize Pygame
pygame.init()

# Constants
SCREEN_WIDTH = 1400
SCREEN_HEIGHT = 900
FPS = 60

# Realistic color palette
BACKGROUND = (34, 139, 34)  # Grass green
ROAD_COLOR = (105, 105, 105) # Asphalt grey
WHITE = (255, 255, 255)
BLACK = (10, 10, 10)

# Realistic object colors
VEHICLE_COLOR = (220, 0, 0)      # Red car
BUILDING_COLOR = (139, 137, 137) # Grey
DYNAMIC_OBSTACLE_COLOR = (0, 0, 200) # Blue car
PATH_COLOR = (0, 100, 255)      # Standard blue
GOAL_COLOR = (0, 200, 0)        # Standard green

# Traffic light colors
TL_RED = (255, 0, 0)
TL_YELLOW = (255, 220, 0)
TL_GREEN = (0, 200, 0)

# UI colors (Light Mode)
PANEL_BG = (240, 240, 240)
PANEL_BORDER = (100, 100, 100)
TEXT_COLOR = (10, 10, 10)
ACCENT_COLOR = (0, 100, 200) # Standard blue
# --- MODIFIED --- Added color for new controls background
HELP_BG_COLOR = (10, 10, 10, 180) # Semi-transparent dark


@dataclass
class Vehicle:
    """Self-driving vehicle with sensors"""
    x: float
    y: float
    angle: float  # in radians
    speed: float = 0
    max_speed: float = 6
    acceleration: float = 0.15
    brake_force: float = 0.25
    steering_angle: float = 0
    max_steering: float = 0.06
    turn_rate: float = 0.005
    
    # Dimensions
    width: float = 45
    height: float = 28
    
    # Sensors
    lidar_range: float = 250
    lidar_angles: int = 24
    camera_fov: float = 60
    
    # State
    reached_goal: bool = False
    
    def __post_init__(self):
        self.lidar_readings = []
        self.camera_image = []
        self.path = []
        self.current_waypoint = 0

@dataclass
class Obstacle:
    """Static or dynamic obstacle"""
    x: float
    y: float
    radius: float
    is_dynamic: bool = False
    velocity: Tuple[float, float] = (0, 0)
    color: Tuple[int, int, int] = BUILDING_COLOR

@dataclass
class TrafficLight:
    """Traffic light object"""
    x: float
    y: float
    state: str = "red"
    timer: float = 0
    red_duration: float = 4
    yellow_duration: float = 1.5
    green_duration: float = 4

class PathPlanner:
    """A* path planning for the vehicle"""
    
    def __init__(self, grid_size=20):
        self.grid_size = grid_size
        self.grid_width = SCREEN_WIDTH // grid_size
        self.grid_height = SCREEN_HEIGHT // grid_size
        self.occupancy_grid = np.zeros((self.grid_height, self.grid_width))
    
    def update_grid(self, obstacles: List[Obstacle], inflation=2):
        """Update occupancy grid with obstacles"""
        self.occupancy_grid.fill(0)
        
        for obs in obstacles:
            grid_x = int(obs.x / self.grid_size)
            grid_y = int(obs.y / self.grid_size)
            radius_cells = int(obs.radius / self.grid_size) + inflation
            
            for dy in range(-radius_cells, radius_cells + 1):
                for dx in range(-radius_cells, radius_cells + 1):
                    if dx*dx + dy*dy <= radius_cells*radius_cells:
                        gx, gy = grid_x + dx, grid_y + dy
                        if 0 <= gx < self.grid_width and 0 <= gy < self.grid_height:
                            self.occupancy_grid[gy, gx] = 1
    
    def heuristic(self, a, b):
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def get_neighbors(self, node):
        x, y = node
        neighbors = []
        directions = [(0,1), (1,1), (1,0), (1,-1), (0,-1), (-1,-1), (-1,0), (-1,1)]
        
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            if 0 <= nx < self.grid_width and 0 <= ny < self.grid_height:
                if self.occupancy_grid[ny, nx] == 0:
                    cost = 1.414 if dx != 0 and dy != 0 else 1.0
                    neighbors.append(((nx, ny), cost))
        return neighbors
    
    def find_path(self, start, goal):
        """A* pathfinding"""
        start_grid = (int(start[0]/self.grid_size), int(start[1]/self.grid_size))
        goal_grid = (int(goal[0]/self.grid_size), int(goal[1]/self.grid_size))
        
        if not (0 <= start_grid[0] < self.grid_width and 0 <= start_grid[1] < self.grid_height):
            return None
        if not (0 <= goal_grid[0] < self.grid_width and 0 <= goal_grid[1] < self.grid_height):
            return None
        
        if self.occupancy_grid[start_grid[1], start_grid[0]] == 1:
            return None
        if self.occupancy_grid[goal_grid[1], goal_grid[0]] == 1:
            return None
        
        open_set = [(0, 0, start_grid)]
        came_from = {}
        g_score = {start_grid: 0}
        open_hash = {start_grid}
        counter = 1
        
        while open_set:
            _, _, current = heapq.heappop(open_set)
            open_hash.remove(current)
            
            if current == goal_grid:
                path = []
                while current in came_from:
                    path.append((current[0]*self.grid_size, current[1]*self.grid_size))
                    current = came_from[current]
                path.reverse()
                return self.smooth_path(path)
            
            for neighbor, cost in self.get_neighbors(current):
                tentative_g = g_score[current] + cost
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, goal_grid)
                    
                    if neighbor not in open_hash:
                        heapq.heappush(open_set, (f_score, counter, neighbor))
                        counter += 1
                        open_hash.add(neighbor)
        
        return None
    
    def smooth_path(self, path):
        """Simple path smoothing"""
        if len(path) <= 2:
            return path
        
        smoothed = path.copy()
        for _ in range(15):
            for i in range(1, len(smoothed) - 1):
                x = 0.7 * smoothed[i][0] + 0.15 * (smoothed[i-1][0] + smoothed[i+1][0])
                y = 0.7 * smoothed[i][1] + 0.15 * (smoothed[i-1][1] + smoothed[i+1][1])
                smoothed[i] = (x, y)
        
        return smoothed

class AutonomousVehicleSimulator:
    """Main simulator class with modern UI"""
    
    def __init__(self):
        self.screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
        pygame.display.set_caption("🚗 Autonomous Vehicle Simulator")
        self.clock = pygame.time.Clock()
        
        # Load fonts
        self.title_font = pygame.font.Font(None, 48)
        self.font = pygame.font.Font(None, 28)
        self.small_font = pygame.font.Font(None, 22)
        
        # Initialize components
        self.vehicle = Vehicle(100, SCREEN_HEIGHT // 2, 0)
        self.obstacles = self.create_city_environment()
        self.traffic_lights = self.create_traffic_lights()
        self.path_planner = PathPlanner(grid_size=20)
        
        # Goal position
        self.goal = (SCREEN_WIDTH - 150, SCREEN_HEIGHT // 2)
        
        # Control mode
        self.autonomous_mode = True
        self.show_sensors = True
        self.show_path = True
        self.show_help = True
        
        # Goal reached flag
        self.goal_reached = False
        self.completion_time = 0
        
        # Plan initial path
        self.replan_path()
    
    def create_city_environment(self):
        """Create modern city environment"""
        obstacles = []
        
        # Buildings
        obstacles.append(Obstacle(300, 200, 70))
        obstacles.append(Obstacle(550, 650, 60))
        obstacles.append(Obstacle(750, 300, 80))
        obstacles.append(Obstacle(950, 600, 65))
        obstacles.append(Obstacle(650, 150, 50))
        obstacles.append(Obstacle(1100, 400, 55))
        
        # Moving obstacles (vehicles)
        obstacles.append(Obstacle(450, 450, 22, True, (1.2, 0.6), DYNAMIC_OBSTACLE_COLOR))
        obstacles.append(Obstacle(850, 250, 22, True, (-1, 0.4), DYNAMIC_OBSTACLE_COLOR))
        obstacles.append(Obstacle(400, 700, 20, True, (0.8, -0.5), DYNAMIC_OBSTACLE_COLOR))
        
        return obstacles
    
    def create_traffic_lights(self):
        """Create traffic lights"""
        lights = [
            TrafficLight(500, 380),
            TrafficLight(800, 500),
            TrafficLight(1050, 300),
        ]
        return lights
    
    def replan_path(self):
        """Replan path to goal"""
        if self.goal_reached:
            return
        
        self.path_planner.update_grid(self.obstacles)
        path = self.path_planner.find_path(
            (self.vehicle.x, self.vehicle.y),
            self.goal
        )
        if path:
            self.vehicle.path = path
            self.vehicle.current_waypoint = 0
    
    def simulate_lidar(self):
        """Simulate LiDAR sensor"""
        readings = []
        angle_step = 2 * math.pi / self.vehicle.lidar_angles
        
        for i in range(self.vehicle.lidar_angles):
            angle = self.vehicle.angle + i * angle_step
            
            min_dist = self.vehicle.lidar_range
            hit_point = None
            
            for dist in range(0, int(self.vehicle.lidar_range), 5):
                x = self.vehicle.x + dist * math.cos(angle)
                y = self.vehicle.y + dist * math.sin(angle)
                
                if x < 0 or x > SCREEN_WIDTH or y < 0 or y > SCREEN_HEIGHT:
                    min_dist = dist
                    hit_point = (x, y)
                    break
                
                for obs in self.obstacles:
                    dx = x - obs.x
                    dy = y - obs.y
                    if dx*dx + dy*dy <= obs.radius*obs.radius:
                        min_dist = dist
                        hit_point = (x, y)
                        break
                
                if hit_point:
                    break
            
            readings.append({
                'angle': angle,
                'distance': min_dist,
                'hit_point': hit_point if hit_point else (
                    self.vehicle.x + min_dist * math.cos(angle),
                    self.vehicle.y + min_dist * math.sin(angle)
                )
            })
        
        self.vehicle.lidar_readings = readings
    
    def check_traffic_lights(self):
        """Check if vehicle needs to stop for traffic lights"""
        for light in self.traffic_lights:
            dx = light.x - self.vehicle.x
            dy = light.y - self.vehicle.y
            distance = math.sqrt(dx*dx + dy*dy)
            
            if distance < 120 and light.state == "red":
                return True
        return False
    
    def obstacle_avoidance(self):
        """Calculate steering to avoid immediate obstacles"""
        if not self.vehicle.lidar_readings:
            return 0
        
        closest = min(self.vehicle.lidar_readings, key=lambda r: r['distance'])
        
        if closest['distance'] < 90:
            relative_angle = closest['angle'] - self.vehicle.angle
            while relative_angle > math.pi:
                relative_angle -= 2 * math.pi
            while relative_angle < -math.pi:
                relative_angle += 2 * math.pi
            
            return -relative_angle * 0.4
        
        return 0
    
    def path_following(self):
        """Follow planned path and drive to goal"""
        
        if self.goal_reached:
            return 0, 0 

        goal_dx = self.goal[0] - self.vehicle.x
        goal_dy = self.goal[1] - self.vehicle.y
        goal_distance = math.sqrt(goal_dx*goal_dx + goal_dy*goal_dy)
        
        if goal_distance < 50:
            self.goal_reached = True
            self.completion_time = pygame.time.get_ticks() / 1000
            print("🎉 GOAL REACHED!")
            return 0, 0

        target = self.goal
        
        if self.vehicle.path and self.vehicle.current_waypoint < len(self.vehicle.path):
            target_waypoint = self.vehicle.path[self.vehicle.current_waypoint]
            target = target_waypoint
            
            wp_dx = target_waypoint[0] - self.vehicle.x
            wp_dy = target_waypoint[1] - self.vehicle.y
            wp_distance = math.sqrt(wp_dx*wp_dx + wp_dy*wp_dy)
            
            if wp_distance < 45: 
                self.vehicle.current_waypoint += 1
                
                if self.vehicle.current_waypoint >= len(self.vehicle.path):
                    target = self.goal
                else:
                    target = self.vehicle.path[self.vehicle.current_waypoint]
        
        dx = target[0] - self.vehicle.x
        dy = target[1] - self.vehicle.y
        
        target_angle = math.atan2(dy, dx)
        angle_diff = target_angle - self.vehicle.angle
        
        while angle_diff > math.pi:
            angle_diff -= 2 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2 * math.pi
        
        steering = angle_diff * 0.6
        
        if goal_distance < 150 or abs(angle_diff) > 0.5:
            speed = self.vehicle.max_speed * 0.6
        else:
            speed = self.vehicle.max_speed
        
        return steering, speed

    def update_vehicle(self, dt):
        """Update vehicle physics and control"""
        if self.goal_reached and self.autonomous_mode:
            self.vehicle.speed *= 0.9
            if self.vehicle.speed < 0.1:
                self.vehicle.speed = 0
            return
        
        if self.autonomous_mode:
            self.simulate_lidar()
            
            at_red_light = self.check_traffic_lights()
            
            if at_red_light:
                target_speed = 0
                steering = 0
            else:
                steering, target_speed = self.path_following()
                avoidance = self.obstacle_avoidance()
                steering += avoidance
            
            steering = max(-self.vehicle.max_steering, 
                          min(self.vehicle.max_steering, steering))
            self.vehicle.steering_angle = steering
            
            if self.vehicle.speed < target_speed:
                self.vehicle.speed += self.vehicle.acceleration
            else:
                self.vehicle.speed -= self.vehicle.acceleration * 0.5
        
        # Apply physics
        self.vehicle.angle += self.vehicle.steering_angle
        self.vehicle.x += self.vehicle.speed * math.cos(self.vehicle.angle)
        self.vehicle.y += self.vehicle.speed * math.sin(self.vehicle.angle)
        
        # Keep in bounds
        self.vehicle.x = max(50, min(SCREEN_WIDTH - 50, self.vehicle.x))
        self.vehicle.y = max(50, min(SCREEN_HEIGHT - 50, self.vehicle.y))
    
    def update_obstacles(self, dt):
        """Update dynamic obstacles"""
        for obs in self.obstacles:
            if obs.is_dynamic:
                obs.x += obs.velocity[0]
                obs.y += obs.velocity[1]
                
                if obs.x < obs.radius or obs.x > SCREEN_WIDTH - obs.radius:
                    obs.velocity = (-obs.velocity[0], obs.velocity[1])
                if obs.y < obs.radius or obs.y > SCREEN_HEIGHT - obs.radius:
                    obs.velocity = (obs.velocity[0], -obs.velocity[1])
    
    def update_traffic_lights(self, dt):
        """Update traffic light states"""
        for light in self.traffic_lights:
            light.timer += dt
            
            if light.state == "red" and light.timer > light.red_duration:
                light.state = "green"
                light.timer = 0
            elif light.state == "green" and light.timer > light.green_duration:
                light.state = "yellow"
                light.timer = 0
            elif light.state == "yellow" and light.timer > light.yellow_duration:
                light.state = "red"
                light.timer = 0
    
    def draw(self):
        """Draw everything with realistic design"""
        self.screen.fill(BACKGROUND)
        
        # Draw simple roads
        pygame.draw.rect(self.screen, ROAD_COLOR, (0, 300, SCREEN_WIDTH, 300))
        pygame.draw.rect(self.screen, ROAD_COLOR, (250, 0, 200, SCREEN_HEIGHT))
        pygame.draw.rect(self.screen, ROAD_COLOR, (650, 0, 200, SCREEN_HEIGHT))
        pygame.draw.rect(self.screen, ROAD_COLOR, (1050, 0, 200, SCREEN_HEIGHT))
        
        # Draw path
        if self.show_path and self.vehicle.path:
            for i in range(len(self.vehicle.path) - 1):
                pygame.draw.line(self.screen, PATH_COLOR, 
                               self.vehicle.path[i], 
                               self.vehicle.path[i+1], 3)
        
        # Draw obstacles
        for obs in self.obstacles:
            pygame.draw.circle(self.screen, obs.color, 
                             (int(obs.x), int(obs.y)), int(obs.radius))
            pygame.draw.circle(self.screen, BLACK, 
                             (int(obs.x), int(obs.y)), int(obs.radius), 2)
            
            if obs.is_dynamic:
                end_x = obs.x + obs.velocity[0] * 25
                end_y = obs.y + obs.velocity[1] * 25
                pygame.draw.line(self.screen, WHITE, 
                               (obs.x, obs.y), (end_x, end_y), 3)
        
        # Draw traffic lights
        for light in self.traffic_lights:
            color = TL_RED if light.state == "red" else \
                   TL_YELLOW if light.state == "yellow" else TL_GREEN
            
            pygame.draw.circle(self.screen, color, 
                             (int(light.x), int(light.y)), 18)
            pygame.draw.circle(self.screen, BLACK, 
                             (int(light.x), int(light.y)), 18, 2)
        
        # Draw LiDAR
        if self.show_sensors and self.vehicle.lidar_readings:
            for reading in self.vehicle.lidar_readings:
                if reading['hit_point']:
                    pygame.draw.line(self.screen, (*BLACK, 100),
                                   (self.vehicle.x, self.vehicle.y),
                                   reading['hit_point'], 1)
                    if reading['distance'] < self.vehicle.lidar_range:
                        pygame.draw.circle(self.screen, TL_RED, 
                                         (int(reading['hit_point'][0]), 
                                          int(reading['hit_point'][1])), 4)
        
        # Draw vehicle
        corners = self.get_vehicle_corners()
        
        pygame.draw.polygon(self.screen, VEHICLE_COLOR, corners)
        pygame.draw.polygon(self.screen, BLACK, corners, 3)
        
        # Direction indicator
        front_x = self.vehicle.x + 35 * math.cos(self.vehicle.angle)
        front_y = self.vehicle.y + 35 * math.sin(self.vehicle.angle)
        pygame.draw.line(self.screen, PATH_COLOR, 
                        (self.vehicle.x, self.vehicle.y),
                        (front_x, front_y), 4)
        
        # Draw goal
        goal_radius = 25
        
        if not self.goal_reached:
            pygame.draw.circle(self.screen, GOAL_COLOR, self.goal, goal_radius)
            pygame.draw.circle(self.screen, WHITE, self.goal, goal_radius, 3)
            
            # Draw flag icon
            flag_x, flag_y = self.goal
            pygame.draw.line(self.screen, WHITE, (flag_x, flag_y-10), (flag_x, flag_y+10), 2)
            points = [(flag_x, flag_y-10), (flag_x+15, flag_y-5), (flag_x, flag_y)]
            pygame.draw.polygon(self.screen, TL_YELLOW, points)
        
        # Draw UI
        self.draw_modern_ui()
        # --- MODIFIED --- Call new function to draw controls
        self.draw_controls_help()
        
        # Goal reached message
        if self.goal_reached:
            self.draw_completion_screen()
        
        pygame.display.flip()
    
    def get_vehicle_corners(self):
        """Get vehicle corner positions"""
        cos_a = math.cos(self.vehicle.angle)
        sin_a = math.sin(self.vehicle.angle)
        
        corners = []
        offsets = [
            (self.vehicle.width/2, self.vehicle.height/2),
            (self.vehicle.width/2, -self.vehicle.height/2),
            (-self.vehicle.width/2, -self.vehicle.height/2),
            (-self.vehicle.width/2, self.vehicle.height/2)
        ]
        
        for dx, dy in offsets:
            x = self.vehicle.x + dx * cos_a - dy * sin_a
            y = self.vehicle.y + dx * sin_a + dy * cos_a
            corners.append((x, y))
        
        return corners
    
    # --- MODIFIED --- Controls removed from this function, panel made smaller
    def draw_modern_ui(self):
        """Draw UI panel (with new light-mode colors)"""
        # Main panel (shorter height)
        panel_rect = pygame.Rect(10, 10, 320, 170) 
        pygame.draw.rect(self.screen, PANEL_BG, panel_rect, border_radius=15)
        pygame.draw.rect(self.screen, PANEL_BORDER, panel_rect, 2, border_radius=15)
        
        y = 25
        
        # Title
        title = self.font.render("🚗 VEHICLE STATUS", True, ACCENT_COLOR)
        self.screen.blit(title, (25, y))
        y += 45
        
        # Status info
        mode_color = GOAL_COLOR if self.autonomous_mode else (255, 140, 0) # Green or Orange
        mode_text = "AUTONOMOUS" if self.autonomous_mode else "MANUAL"
        
        info = [
            (f"Mode: {mode_text}", mode_color),
            (f"Speed: {self.vehicle.speed:.1f} u/s", TEXT_COLOR),
            (f"Waypoint: {self.vehicle.current_waypoint}/{len(self.vehicle.path)}", TEXT_COLOR),
        ]
        
        for text, color in info:
            surface = self.small_font.render(text, True, color)
            self.screen.blit(surface, (25, y))
            y += 28
    
    # --- MODIFIED --- New function to draw controls at the bottom
    def draw_controls_help(self):
        """Draw control help text at the bottom center"""
        # This is where the controls text is rendered!
        text = "SPACE: Toggle Mode  |  R: Replan Path  |  S: Toggle Sensors  |  P: Toggle Path  |  ESC: Quit"
        surface = self.small_font.render(text, True, WHITE)
        text_rect = surface.get_rect(center=(SCREEN_WIDTH // 2, SCREEN_HEIGHT - 30))
        
        # Draw semi-transparent background for readability
        bg_rect = text_rect.inflate(20, 10) # Add padding
        bg_surface = pygame.Surface(bg_rect.size, pygame.SRCALPHA)
        bg_surface.fill(HELP_BG_COLOR)
        
        self.screen.blit(bg_surface, bg_rect)
        self.screen.blit(surface, text_rect)
    
    def draw_completion_screen(self):
        """Draw goal completion overlay"""
        overlay = pygame.Surface((SCREEN_WIDTH, SCREEN_HEIGHT), pygame.SRCALPHA)
        overlay.fill((240, 240, 240, 180)) 
        self.screen.blit(overlay, (0, 0))
        
        # Success message
        title = self.title_font.render("🎉 GOAL REACHED!", True, GOAL_COLOR)
        title_rect = title.get_rect(center=(SCREEN_WIDTH//2, SCREEN_HEIGHT//2 - 60))
        self.screen.blit(title, title_rect)
        
        time_text = self.font.render(f"Time: {self.completion_time:.1f}s", True, TEXT_COLOR)
        time_rect = time_text.get_rect(center=(SCREEN_WIDTH//2, SCREEN_HEIGHT//2))
        self.screen.blit(time_text, time_rect)
        
        restart_text = self.small_font.render("Press R to set new goal | ESC to quit", True, ACCENT_COLOR)
        restart_rect = restart_text.get_rect(center=(SCREEN_WIDTH//2, SCREEN_HEIGHT//2 + 50))
        self.screen.blit(restart_text, restart_rect)
    
    def handle_input(self):
        """Handle keyboard input with better manual control"""
        keys = pygame.key.get_pressed()
        
        if not self.autonomous_mode:
            if keys[pygame.K_UP]:
                self.vehicle.speed = min(self.vehicle.max_speed, 
                                        self.vehicle.speed + self.vehicle.acceleration)
            elif keys[pygame.K_DOWN]:
                self.vehicle.speed = max(0, self.vehicle.speed - self.vehicle.brake_force)
            else:
                self.vehicle.speed *= 0.98
            
            if keys[pygame.K_LEFT]:
                self.vehicle.steering_angle = max(-self.vehicle.max_steering, 
                                                self.vehicle.steering_angle - self.vehicle.turn_rate)
            elif keys[pygame.K_RIGHT]:
                self.vehicle.steering_angle = min(self.vehicle.max_steering, 
                                                self.vehicle.steering_angle + self.vehicle.turn_rate)
            else:
                self.vehicle.steering_angle *= 0.8
    
    def run(self):
        """Main game loop"""
        running = True
        
        print("🚗 Autonomous Vehicle Simulator Started!")
        print("Press ESC to quit")
        
        while running:
            dt = self.clock.tick(FPS) / 1000.0
            
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        print("👋 Exiting simulator...")
                        running = False
                    elif event.key == pygame.K_SPACE:
                        self.autonomous_mode = not self.autonomous_mode
                        print(f"Mode: {'AUTONOMOUS' if self.autonomous_mode else 'MANUAL'}")
                    elif event.key == pygame.K_r:
                        if self.goal_reached:
                            self.goal = (
                                np.random.randint(200, SCREEN_WIDTH - 200),
                                np.random.randint(200, SCREEN_HEIGHT - 200)
                            )
                            self.goal_reached = False
                            print(f"New goal set: {self.goal}")
                        self.replan_path()
                        print("Path replanned!")
                    elif event.key == pygame.K_s:
                        self.show_sensors = not self.show_sensors
                        print(f"Sensors: {'ON' if self.show_sensors else 'OFF'}")
                    elif event.key == pygame.K_p:
                        self.show_path = not self.show_path
                        print(f"Path display: {'ON' if self.show_path else 'OFF'}")
            
            self.handle_input()
            self.update_vehicle(dt)
            self.update_obstacles(dt)
            self.update_traffic_lights(dt)
            self.draw()
        
        pygame.quit()
        print("✨ Simulator closed successfully!")


def main():
    """Initializes and runs the AutonomousVehicleSimulator."""
    simulator = AutonomousVehicleSimulator()
    simulator.run()

# Run the simulator
if __name__ == "__main__":
    main()