# Flying-Wing Drone Swarm Simulation

A realistic boids flocking simulation featuring flying-wing drones with advanced collision avoidance, obstacle navigation, and interactive controls.

![Python](https://img.shields.io/badge/python-3.7+-blue.svg)
![Pygame](https://img.shields.io/badge/pygame-2.0+-green.svg)
![License](https://img.shields.io/badge/license-MIT-blue.svg)

## Features

- 🚁 **Advanced Flocking Behavior**: Cohesion, alignment, and separation forces with configurable parameters
- 🛡️ **Hard Collision Avoidance**: Drones maintain minimum spacing and never collide
- 🚫 **Strict No-Go Zones**: Predictive obstacle avoidance with visual safety zones (drones cannot enter red zones)
- 🎯 **Interactive Target Control**: Click to set manual targets or enable random mode
- 🎲 **Random Target Mode**: Auto-switching targets at random intervals (1-3 seconds)
- 🖥️ **Fullscreen Support**: Automatically adapts to screen resolution
- 🔧 **Configurable Parameters**: Adjust flock size, spawn count, and display modes via environment variables

## Demo

The simulation features:
- **Blue triangles**: Flying-wing drones that flock together
- **Green circle**: Target position that drones move toward
- **Red circles**: Obstacles with translucent safety zones
- **Realistic physics**: No bouncing - drones redirect smoothly like real aircraft

## Installation

### Prerequisites

- Python 3.7 or higher
- pip (Python package manager)

### Setup

1. Clone the repository:
```bash
git clone https://github.com/yourusername/swarm_sim.git
cd swarm_sim
```

2. Install dependencies:
```bash
pip install -r requirements.txt
```

## Usage

### Basic Usage

Run the simulation in windowed mode:
```bash
python boids.py
```

### Fullscreen Mode

Run in fullscreen (press ESC to exit):
```bash
BOIDS_FULLSCREEN=1 python boids.py
```

### Custom Flock Size

Adjust the number of drones:
```bash
BOIDS_N=200 python boids.py
```

### Combined Options

Fullscreen with 300 drones:
```bash
BOIDS_FULLSCREEN=1 BOIDS_N=300 python boids.py
```

## Controls

| Key/Action | Function |
|------------|----------|
| **R** | Toggle random target mode (target switches every 1-3 seconds) |
| **Mouse Click** | Set manual target position (disables random mode) |
| **ESC** | Exit the simulation |
| **Close Window** | Exit the simulation |

## Configuration

### Environment Variables

| Variable | Default | Description |
|----------|---------|-------------|
| `BOIDS_N` | `120` | Number of drones in the flock |
| `BOIDS_FULLSCREEN` | `0` | Enable fullscreen mode (`1` = on, `0` = off) |

### Code Parameters

Edit the parameters in `boids.py` to customize behavior:

```python
# Movement parameters
MIN_SPEED = 2.0          # Minimum drone speed
MAX_SPEED = 4.0          # Maximum drone speed
MAX_FORCE = 0.15         # Maximum steering force
TURN_LIMIT = 0.2         # Maximum turn rate per frame

# Flocking parameters
VISION_RADIUS = 60       # How far drones can "see" neighbors
MIN_RADIUS = 18          # Minimum separation distance
COHESION_STRENGTH = 0.002      # Attraction to flock center
ALIGNMENT_STRENGTH = 0.05      # Velocity matching strength
SEPARATION_STRENGTH = 1.6      # Repulsion from neighbors
HARD_AVOID_RADIUS = MIN_RADIUS * 1.5  # Critical avoidance distance
```

## Technical Details

### Flocking Algorithm

The simulation implements Craig Reynolds' boids algorithm with enhancements:

1. **Cohesion**: Drones steer toward the average position of nearby flockmates
2. **Alignment**: Drones match velocity with nearby flockmates
3. **Separation**: Drones avoid crowding nearby flockmates
4. **Hard Collision Avoidance**: Strong repulsion when distance < `HARD_AVOID_RADIUS`
5. **Obstacle Avoidance**: Predictive lookahead with strong repulsion from safety zones
6. **Target Following**: Gentle attraction to user-defined or random target

### Obstacle Safety Enforcement

Unlike traditional boids, this simulation enforces strict no-go zones:
- Drones predict future positions based on current velocity
- Strong repulsion forces activate near obstacles
- Post-update enforcement: drones inside safety zones are pushed out
- Velocity redirection prevents immediate re-entry
- No bouncing behavior - smooth aerodynamic response

### Performance

- Runs at 60 FPS on modern hardware
- Efficient O(n²) neighbor search (suitable for 100-500 drones)
- Optimized rendering with pygame surfaces for translucent zones

## Project Structure

```
swarm_sim/
├── boids.py           # Main simulation code
├── README.md          # This file
├── requirements.txt   # Python dependencies
├── LICENSE            # MIT License
└── .gitignore         # Git ignore patterns
```

## Contributing

Contributions are welcome! Here are some ideas:

- Add spatial partitioning (quadtree) for better performance with large flocks
- Implement predator/prey dynamics
- Add wind/turbulence effects
- Create configuration file support (YAML/JSON)
- Add recording/replay functionality
- Implement different drone types with varying behaviors

## License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## Acknowledgments

- Inspired by Craig Reynolds' [Boids algorithm](https://www.red3d.com/cwr/boids/) (1986)
- Built with [Pygame](https://www.pygame.org/)

## Author

Created with ❤️ for realistic drone swarm simulation

---

**Enjoy the simulation! Press R for random mode and watch the drones dance!** 🚁✨
