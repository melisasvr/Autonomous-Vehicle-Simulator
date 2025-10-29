"""
Advanced Path Planning Module for Pygame Autonomous Vehicle Simulator
Compatible with the lightweight simulator - includes A* and RRT algorithms
"""

import numpy as np
import heapq
from typing import List, Tuple, Optional
import math

class AdvancedPathPlanner:
    def __init__(self, screen_width=1200, screen_height=800, grid_resolution=20):
        """
        Initialize advanced path planner for Pygame simulator
        
        Args:
            screen_width: Width of the simulation screen
            screen_height: Height of the simulation screen
            grid_resolution: Size of each grid cell in pixels
        """
        self.screen_width = screen_width
        self.screen_height = screen_height
        self.grid_resolution = grid_resolution
        self.grid_width = screen_width // grid_resolution
        self.grid_height = screen_height // grid_resolution
        self.occupancy_grid = np.zeros((self.grid_height, self.grid_width), dtype=np.uint8)
        
    def update_grid(self, obstacles, inflation_radius=2):
        """
        Create occupancy grid from obstacles
        
        Args:
            obstacles: List of Obstacle objects with x, y, radius attributes
            inflation_radius: Safety margin in grid cells
        """
        self.occupancy_grid.fill(0)
        
        for obs in obstacles:
            # Convert to grid coordinates
            grid_x = int(obs.x / self.grid_resolution)
            grid_y = int(obs.y / self.grid_resolution)
            
            # Mark cells as occupied with inflation
            radius_cells = int(obs.radius / self.grid_resolution) + inflation_radius
            
            for dy in range(-radius_cells, radius_cells + 1):
                for dx in range(-radius_cells, radius_cells + 1):
                    if dx*dx + dy*dy <= radius_cells*radius_cells:
                        gx, gy = grid_x + dx, grid_y + dy
                        if 0 <= gx < self.grid_width and 0 <= gy < self.grid_height:
                            self.occupancy_grid[gy, gx] = 1
    
    def world_to_grid(self, x, y):
        """Convert world (pixel) coordinates to grid coordinates"""
        grid_x = int(x / self.grid_resolution)
        grid_y = int(y / self.grid_resolution)
        return grid_x, grid_y
    
    def grid_to_world(self, grid_x, grid_y):
        """Convert grid coordinates to world (pixel) coordinates"""
        x = grid_x * self.grid_resolution
        y = grid_y * self.grid_resolution
        return x, y
    
    def heuristic(self, a, b):
        """Euclidean distance heuristic"""
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def get_neighbors(self, node):
        """Get valid neighboring cells (8-connected)"""
        x, y = node
        neighbors = []
        
        # 8 directions: N, NE, E, SE, S, SW, W, NW
        directions = [
            (0, 1), (1, 1), (1, 0), (1, -1),
            (0, -1), (-1, -1), (-1, 0), (-1, 1)
        ]
        
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            
            # Check bounds
            if 0 <= nx < self.grid_width and 0 <= ny < self.grid_height:
                # Check if cell is free
                if self.occupancy_grid[ny, nx] == 0:
                    # Cost is higher for diagonal moves
                    cost = 1.414 if dx != 0 and dy != 0 else 1.0
                    neighbors.append(((nx, ny), cost))
        
        return neighbors
    
    def find_path(self, start, goal, algorithm='astar'):
        """
        Find path from start to goal
        
        Args:
            start: (x, y) start position in world coordinates
            goal: (x, y) goal position in world coordinates
            algorithm: 'astar' or 'rrt'
            
        Returns:
            List of (x, y) waypoints in world coordinates, or None if no path found
        """
        if algorithm == 'astar':
            return self.astar(start, goal)
        elif algorithm == 'rrt':
            return self.rrt_plan(start, goal)
        else:
            print(f"Unknown algorithm: {algorithm}")
            return None
    
    def astar(self, start, goal):
        """
        A* pathfinding algorithm
        
        Args:
            start: (x, y) start position in world coordinates
            goal: (x, y) goal position in world coordinates
            
        Returns:
            List of (x, y) waypoints in world coordinates, or None if no path found
        """
        # Convert to grid coordinates
        start_grid = self.world_to_grid(*start)
        goal_grid = self.world_to_grid(*goal)
        
        # Check bounds
        if not (0 <= start_grid[0] < self.grid_width and 0 <= start_grid[1] < self.grid_height):
            print("Start position out of bounds!")
            return None
        if not (0 <= goal_grid[0] < self.grid_width and 0 <= goal_grid[1] < self.grid_height):
            print("Goal position out of bounds!")
            return None
        
        # Check if start or goal is in obstacle
        if self.occupancy_grid[start_grid[1], start_grid[0]] == 1:
            print("Start position is inside obstacle!")
            return None
        if self.occupancy_grid[goal_grid[1], goal_grid[0]] == 1:
            print("Goal position is inside obstacle!")
            return None
        
        # Priority queue: (f_score, counter, node)
        counter = 0
        open_set = [(0, counter, start_grid)]
        counter += 1
        
        # Track visited nodes
        came_from = {}
        g_score = {start_grid: 0}
        f_score = {start_grid: self.heuristic(start_grid, goal_grid)}
        
        open_set_hash = {start_grid}
        
        while open_set:
            # Get node with lowest f_score
            current_f, _, current = heapq.heappop(open_set)
            open_set_hash.remove(current)
            
            # Check if goal reached
            if current == goal_grid:
                # Reconstruct path
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()
                
                # Convert to world coordinates and smooth
                world_path = [self.grid_to_world(p[0], p[1]) for p in path]
                return self.smooth_path(world_path)
            
            # Explore neighbors
            for neighbor, cost in self.get_neighbors(current):
                tentative_g = g_score[current] + cost
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self.heuristic(neighbor, goal_grid)
                    
                    if neighbor not in open_set_hash:
                        heapq.heappush(open_set, (f_score[neighbor], counter, neighbor))
                        counter += 1
                        open_set_hash.add(neighbor)
        
        print("No path found with A*!")
        return None
    
    def smooth_path(self, path, max_iterations=50):
        """
        Smooth path using gradient descent approach
        
        Args:
            path: List of waypoints
            max_iterations: Maximum smoothing iterations
            
        Returns:
            Smoothed path
        """
        if len(path) <= 2:
            return path
        
        smoothed = [list(p) for p in path]
        alpha = 0.5  # Smoothing weight
        beta = 0.3   # Distance weight
        
        for _ in range(max_iterations):
            previous = [list(p) for p in smoothed]
            
            for i in range(1, len(smoothed) - 1):
                for j in range(2):  # x and y
                    smoothed[i][j] += alpha * (path[i][j] - smoothed[i][j])
                    smoothed[i][j] += beta * (previous[i-1][j] + previous[i+1][j] - 2*smoothed[i][j])
        
        return [tuple(p) for p in smoothed]
    
    def rrt_plan(self, start, goal, max_iterations=2000, step_size=30, goal_sample_rate=0.15):
        """
        RRT (Rapidly-exploring Random Tree) path planning
        Alternative to A* - better for complex environments with narrow passages
        
        Args:
            start: Start position (x, y) in world coordinates
            goal: Goal position (x, y) in world coordinates
            max_iterations: Maximum iterations
            step_size: Step size for tree growth in pixels
            goal_sample_rate: Probability of sampling goal (0-1)
            
        Returns:
            Path from start to goal or None
        """
        # Node class for RRT tree
        class Node:
            def __init__(self, pos, parent=None):
                self.pos = pos
                self.parent = parent
        
        # Initialize tree with start
        start_node = Node(start)
        nodes = [start_node]
        
        print(f"RRT: Planning from {start} to {goal}")
        
        for iteration in range(max_iterations):
            # Random sampling (goal biasing)
            if np.random.random() < goal_sample_rate:
                rand_pos = goal
            else:
                rand_x = np.random.uniform(0, self.screen_width)
                rand_y = np.random.uniform(0, self.screen_height)
                rand_pos = (rand_x, rand_y)
            
            # Find nearest node
            nearest = min(nodes, key=lambda n: self.heuristic(n.pos, rand_pos))
            
            # Steer towards random point
            direction = math.atan2(rand_pos[1] - nearest.pos[1], 
                                  rand_pos[0] - nearest.pos[0])
            new_x = nearest.pos[0] + step_size * math.cos(direction)
            new_y = nearest.pos[1] + step_size * math.sin(direction)
            new_pos = (new_x, new_y)
            
            # Clamp to screen bounds
            new_x = max(0, min(self.screen_width - 1, new_x))
            new_y = max(0, min(self.screen_height - 1, new_y))
            new_pos = (new_x, new_y)
            
            # Check if collision free
            if self.is_collision_free(nearest.pos, new_pos):
                new_node = Node(new_pos, nearest)
                nodes.append(new_node)
                
                # Check if goal reached
                if self.heuristic(new_pos, goal) < step_size * 1.5:
                    # Try direct connection to goal
                    if self.is_collision_free(new_pos, goal):
                        # Goal found, reconstruct path
                        path = [goal]
                        current = new_node
                        while current is not None:
                            path.append(current.pos)
                            current = current.parent
                        path.reverse()
                        print(f"RRT: Path found with {len(path)} waypoints after {iteration} iterations")
                        return self.smooth_path(path)
            
            # Progress indicator
            if iteration % 500 == 0 and iteration > 0:
                print(f"RRT: Iteration {iteration}/{max_iterations}, nodes: {len(nodes)}")
        
        print(f"RRT: No path found after {max_iterations} iterations")
        return None
    
    def is_collision_free(self, pos1, pos2, num_checks=10):
        """
        Check if line segment between two positions is collision free
        
        Args:
            pos1: Start position (x, y)
            pos2: End position (x, y)
            num_checks: Number of points to check along the line
            
        Returns:
            True if path is collision-free, False otherwise
        """
        for i in range(num_checks + 1):
            t = i / num_checks
            x = pos1[0] + t * (pos2[0] - pos1[0])
            y = pos1[1] + t * (pos2[1] - pos1[1])
            
            grid_x, grid_y = self.world_to_grid(x, y)
            
            # Check bounds
            if not (0 <= grid_x < self.grid_width and 0 <= grid_y < self.grid_height):
                return False
            
            # Check occupancy
            if self.occupancy_grid[grid_y, grid_x] == 1:
                return False
        
        return True
    
    def visualize_grid(self, surface, color=(100, 100, 100), alpha=128):
        """
        Visualize occupancy grid on pygame surface (useful for debugging)
        
        Args:
            surface: Pygame surface to draw on
            color: Color for occupied cells
            alpha: Transparency (0-255)
        """
        import pygame
        overlay = pygame.Surface((self.screen_width, self.screen_height))
        overlay.set_alpha(alpha)
        overlay.fill((255, 255, 255))
        
        for y in range(self.grid_height):
            for x in range(self.grid_width):
                if self.occupancy_grid[y, x] == 1:
                    rect = pygame.Rect(
                        x * self.grid_resolution,
                        y * self.grid_resolution,
                        self.grid_resolution,
                        self.grid_resolution
                    )
                    pygame.draw.rect(overlay, color, rect)
        
        surface.blit(overlay, (0, 0))


# Example: How to integrate with the simulator
"""
To use this in your simulator, replace the PathPlanner class with:

from path_planning import AdvancedPathPlanner

# In __init__:
self.path_planner = AdvancedPathPlanner(
    screen_width=SCREEN_WIDTH, 
    screen_height=SCREEN_HEIGHT,
    grid_resolution=20
)

# To use RRT instead of A*:
def replan_path(self):
    self.path_planner.update_grid(self.obstacles, inflation_radius=2)
    
    # Try A* first (faster)
    path = self.path_planner.find_path(
        (self.vehicle.x, self.vehicle.y),
        self.goal,
        algorithm='astar'
    )
    
    # If A* fails, try RRT (more robust for complex environments)
    if not path:
        print("A* failed, trying RRT...")
        path = self.path_planner.find_path(
            (self.vehicle.x, self.vehicle.y),
            self.goal,
            algorithm='rrt'
        )
    
    if path:
        self.vehicle.path = path
        self.vehicle.current_waypoint = 0

# Optional: Visualize the occupancy grid for debugging
def draw(self):
    # ... existing draw code ...
    
    # Uncomment to see the occupancy grid:
    # self.path_planner.visualize_grid(self.screen)
"""

# Standalone test
if __name__ == "__main__":
    print("Advanced Path Planning Module")
    print("This module is designed to work with the Pygame simulator")
    print("\nFeatures:")
    print("  - A* Algorithm: Fast optimal pathfinding")
    print("  - RRT Algorithm: Robust for complex environments")
    print("  - Path smoothing")
    print("  - Collision checking")
    print("\nTo use: import this module in your simulator")