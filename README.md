# Jello Train Physics Simulation

A 3D physics simulation built with openFrameworks featuring a train carrying a jello cube over procedurally generated
terrain. The simulation demonstrates spring-mass systems, collision detection, and soft-body dynamics.

## Features

- **Spring-Mass System**: 3D grid of interconnected particles forming a jello cube
- **Terrain Generation**: Procedural rolling hills using Perlin noise
- **Physics Simulation**:
  - Gravity and collision detection
  - Spring forces using Hooke's Law
  - Damping for realistic motion
  - Multi-step integration for stability
- **Interactive Camera**: Follows the train smoothly through the terrain
- **Real-time Controls**: Push the train and shake the jello

## Physics Implementation

### Jello Structure

- 5×5×5 grid of particles connected by springs
- Spring constant (k) = 150.0
- Damping factor = 0.98
- Each particle uses Verlet integration for stable physics

### Train Dynamics

- Mass-based physics point
- Terrain-following collision response
- Normal force calculation for slope interaction
- Push force controls for user interaction

### Terrain

- Perlin noise-based height field
- Dynamic generation centered on train position
- Smooth normal calculation for realistic collisions

## Controls

- `LEFT/RIGHT` arrow keys - Push the train left/right
- `SPACE` - Shake the jello
- `M` - Toggle mesh rendering
- Mouse - Rotate camera view

## Building from Source

### Prerequisites

- openFrameworks
- C++ compiler
- For web build: Emscripten

### Compilation

```bash
make
```

### Web Build

```bash
emmake make
```

## Project Structure

```
src/
├── ofApp.cpp/h          - Main application, terrain, jello grid
├── PhysicsPoint.cpp/h   - Individual physics particle
└── main.cpp             - Entry point

bin/em/app/              - WebAssembly build (coming soon)
```

## Implementation Details

- **Multi-step Integration**: 12 sub-steps per frame for stable spring physics
- **Camera Smoothing**: Automatically tracks train with offset positioning
- **Spring Network**: Each particle connects to neighbors in 3D grid
- **Normal Calculation**: Mesh normals computed for proper lighting
