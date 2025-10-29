# 🚗 Autonomous Vehicle Simulator

A lightweight 2D self-driving car simulation built with Python and Pygame. Features realistic path planning, obstacle avoidance, traffic light detection, and LiDAR sensors.

![Python Version](https://img.shields.io/badge/python-3.7%2B-blue)
![License](https://img.shields.io/badge/license-MIT-green)
![Size](https://img.shields.io/badge/size-~10MB-orange)

## ✨ Features

### 🤖 Autonomous Navigation
- **A Path Planning**: Optimal route finding with obstacle avoidance
- **RRT Algorithm**: Alternative pathfinding for complex scenarios (optional)
- **Dynamic Replanning**: Adapts to moving obstacles in real-time
- **Pure Pursuit**: Smooth path following control

### 🔍 Sensors & Detection
- **360° LiDAR**: 24-ray sensor for obstacle detection (250-unit range)
- **Traffic Light Recognition**: Stops at red lights automatically
- **Collision Detection**: Real-time obstacle avoidance
- **Position Tracking**: Precise vehicle localization

### 🚦 Traffic System
- **Traffic Lights**: Red, yellow, and green states with realistic timing
- **Dynamic Obstacles**: Moving vehicles and pedestrians
- **Static Obstacles**: Buildings and city structures

### 🎮 Control Modes
- **Autonomous Mode**: AI-controlled navigation to goal
- **Manual Mode**: User-controlled driving with arrow keys
- **Smooth Transitions**: Toggle between modes seamlessly

### 🎨 Visual Design
- **Realistic Daytime Theme**: Grass background, grey roads
- **Clean UI**: Light-mode status panel
- **Real-time Visualization**: Path, sensors, and obstacles
- **Goal Completion Screen**: Shows time and statistics

## 📦 Installation

### Prerequisites
- Python 3.7 or higher
- pip (Python package manager)

### Quick Setup

1. **Clone or download the project**
```bash
git clone https://github.com/yourusername/autonomous-vehicle-simulator.git
cd autonomous-vehicle-simulator
```

2. **Install dependencies** (only 2 small libraries!)
```bash
pip install pygame numpy
```

3. **Run the simulator**
```bash
python autonomous_vehicle_simulator.py
```

That's it! Total installation size is only ~10MB.

## 🎮 Controls

| Key | Function |
|-----|----------|
| **SPACE** | Toggle between Autonomous and Manual mode |
| **R** | Replan path (or set new random goal after completion) |
| **S** | Toggle sensor visualization on/off |
| **P** | Toggle path display on/off |
| **ESC** | Exit simulator |

### Manual Mode (press SPACE to activate)
| Key | Function |
|-----|----------|
| **↑ (Up Arrow)** | Accelerate |
| **↓ (Down Arrow)** | Brake |
| **← (Left Arrow)** | Steer left |
| **→ (Right Arrow)** | Steer right |

## 🚀 Quick Start Guide

### First Run
1. Launch the simulator: `python autonomous_vehicle_simulator.py`
2. The vehicle (red car) starts in **Autonomous Mode**
3. Watch it navigate to the green goal flag
4. Observe the blue path line and green LiDAR rays

### Understanding the Display

**Vehicle Status Panel (top-left):**
- **Mode**: AUTONOMOUS (green) or MANUAL (orange)
- **Speed**: Current velocity in units per second
- **Waypoint**: Progress along the planned path

**Objects:**
- 🚗 **Red Car**: Your autonomous vehicle
- 🏢 **Grey Circles**: Static obstacles (buildings)
- 🚙 **Blue Circles**: Dynamic obstacles (moving vehicles)
- 🚦 **Red/Yellow/Green Lights**: Traffic lights
- 🏁 **Green Flag**: Destination goal
- 🔵 **Blue Line**: Planned path
- 💚 **Green Rays**: LiDAR sensor beams

### Try This:
1. Press **SPACE** to switch to Manual Mode
2. Use arrow keys to drive the car yourself
3. Press **R** to see the path replan around obstacles
4. Press **S** to hide/show the LiDAR sensors
5. Watch the car stop at red traffic lights!

## 📁 Project Structure

```
autonomous-vehicle-simulator/
│
├── autonomous_vehicle_simulator.py  # Main simulator (run this!)
├── path_planning.py                 # Advanced A* and RRT algorithms
├── README.md                        # This file
└── requirements.txt                 # Python dependencies
```

## 🛠️ How It Works

### 1. **Initialization**
- Creates city environment with roads, buildings, and traffic
- Spawns vehicle at starting position
- Plans initial path to goal using A* algorithm

### 2. **Sensing Loop** (60 FPS)
- **LiDAR** scans 360° environment (24 rays)
- Detects obstacles and measures distances
- Updates occupancy grid for path planning

### 3. **Decision Making**
- Checks traffic light states
- Follows planned path using pure pursuit
- Applies obstacle avoidance if needed
- Adjusts speed based on conditions

### 4. **Control**
- Calculates steering angle (max ±0.06 rad)
- Applies acceleration/braking
- Updates vehicle position and orientation
- **Stops smoothly at goal** (no circling!)

### 5. **Goal Completion**
- Detects when vehicle reaches destination
- Displays completion time
- Allows setting new random goal

## 🔧 Customization

### Modify Vehicle Parameters
```python
# In autonomous_vehicle_simulator.py, Vehicle class
max_speed: float = 6          # Maximum speed
acceleration: float = 0.15    # Acceleration rate
lidar_range: float = 250      # Sensor range
lidar_angles: int = 24        # Number of LiDAR rays
```

### Add More Obstacles
```python
# In create_city_environment() method
obstacles.append(Obstacle(x, y, radius))

# For moving obstacles:
obstacles.append(Obstacle(x, y, radius, True, (vx, vy), DYNAMIC_OBSTACLE_COLOR))
```

### Adjust Traffic Light Timing
```python
# In create_traffic_lights() method
TrafficLight(x, y, red_duration=5, yellow_duration=2, green_duration=4)
```

### Change Environment Size
```python
# At the top of autonomous_vehicle_simulator.py
SCREEN_WIDTH = 1400   # Simulation width
SCREEN_HEIGHT = 900   # Simulation height
```

## 📚 Learning Exercises

### 🟢 Beginner
1. Add more static obstacles to the environment
2. Change traffic light positions and durations
3. Modify vehicle speed and acceleration
4. Experiment with different starting positions

### 🟡 Intermediate
5. Add stop signs (similar to traffic lights)
6. Create lane markings on roads
7. Implement pedestrian crossing zones
8. Add a second autonomous vehicle

### 🔴 Advanced
9. Use RRT path planning instead of A* (see `path_planning.py`)
10. Implement parking scenarios
11. Add camera-based lane detection
12. Create multi-vehicle traffic simulation

## 🧪 Advanced Features (Optional)

### Using RRT Path Planning

The project includes an advanced path planning module with RRT algorithm:

```python
from path_planning import AdvancedPathPlanner

# In __init__, replace PathPlanner with:
self.path_planner = AdvancedPathPlanner(
    screen_width=SCREEN_WIDTH,
    screen_height=SCREEN_HEIGHT,
    grid_resolution=20
)

# Try RRT for complex environments:
path = self.path_planner.find_path(
    (self.vehicle.x, self.vehicle.y),
    self.goal,
    algorithm='rrt'  # or 'astar'
)
```

### Visualize Occupancy Grid

For debugging path planning:

```python
# In draw() method:
self.path_planner.visualize_grid(self.screen)
```

## 🐛 Troubleshooting

### Vehicle gets stuck?
- Press **R** to replan the path
- The planner needs clear space to goal
- Try moving obstacles or changing goal position

### Sensors not visible?
- Press **S** to toggle sensor visualization
- Green rays show LiDAR detection points

### Vehicle too fast/slow?
- Modify `max_speed` in Vehicle class (line ~54)
- Default is 6 units/frame
- Recommended range: 3-10

### Path not showing?
- Press **P** to toggle path display
- Blue line shows the planned route

### Program won't start?
- Ensure Python 3.7+ is installed: `python --version`
- Install dependencies: `pip install pygame numpy`
- Check for error messages in terminal

## 🎓 Understanding the Algorithms

### A* Pathfinding
- **Optimal**: Always finds shortest path
- **Fast**: Good for most scenarios
- **Grid-based**: Uses 20x20 pixel cells
- **8-connected**: Allows diagonal movement

### Pure Pursuit Control
- **Look-ahead**: Targets waypoints ahead on path
- **Smooth**: Gradual steering adjustments
- **Proportional**: Steering proportional to angle error

### Obstacle Avoidance
- **Reactive**: Real-time LiDAR-based detection
- **Safety margin**: 90-unit emergency threshold
- **Steering bias**: Turns away from obstacles

## 💡 Tips & Best Practices

1. **Watch the LiDAR**: Green rays show what the vehicle "sees"
2. **Path Replanning**: Press 'R' if vehicle seems confused
3. **Manual Mode**: Switch to manual to understand controls
4. **Dynamic Obstacles**: Watch how vehicle reacts to moving objects
5. **Traffic Lights**: Vehicle respects traffic rules automatically

## 📊 Performance

- **Frame Rate**: 60 FPS
- **Path Planning**: ~10-50ms for A* algorithm
- **Sensor Range**: 250 units (adjustable)
- **Simulation Area**: 1400x900 pixels (customizable)

## 📄 License
- This project is open source and available under the MIT License.

## 🤝 Contributing
- Contributions are welcome! Feel free to:
- Report bugs
- Suggest new features
- Submit pull requests
- Share your modifications

## 📧 Contact & Support
- **Issues**: Open an issue on GitHub
- **Questions**: Check the troubleshooting section
- **Community**: Share your projects!

## 🙏 Acknowledgments

Built with:
- **Pygame**: Graphics and game loop
- **NumPy**: Numerical computations
- **Python**: Core programming language

- Inspired by real autonomous vehicle research and robotics path planning algorithms.

---

## 🚀 Ready to Start?

```bash
# Install dependencies
pip install pygame numpy

# Run the simulator
python autonomous_vehicle_simulator.py

# Have fun! 🎮
```

**Happy Autonomous Driving! 🚗💨**

---

*Last Updated: 2025*
*Version: 1.0*
