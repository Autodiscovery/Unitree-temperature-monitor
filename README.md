# Unitree H2 EDU (and G1/H1) 3D Web Status Monitor

> **Unitree H2 EDU Quick Start (PC2, Port 8084)**
>
> ```bash
> ./start_h2_monitor.sh
> # Or explicitly:
> /home/unitree/anaconda3/envs/unitree/bin/python dashboard_3d.py --robot h2 --interface eth0 --port 8084
> # Offline simulation mode:
> /home/unitree/anaconda3/envs/unitree/bin/python dashboard_3d.py --robot h2 --port 8084 --simulate
> ```
>
> Open `http://localhost:8084`, `http://192.168.123.162:8084`, or `http://192.168.124.162:8084`.
>
> **H2 EDU Additions:**
> - Official 31-DoF H2 URDF & 34 visual STL meshes (`assets/h2/H2.urdf`, `assets/h2/meshes/`)
> - Live DDS telemetry (`rt/lowstate`, `rt/lf/bmsstate`, `rt/lf/mainboardstate`, `rt/lf/secondary_imu`) throttled to 12 Hz over WebSocket
> - Motion mode / FSM polling (`MotionSwitcherClient` + `LocoClient`), motor fault flags (`motorstate`), dual IMUs, 18S BMS cell monitoring, and PC2 host stats

---

## Original Project Notes (G1/H1)

![G1 3D Visualizer Screenshot](Unitree_dashboard.jpg)

A stunning, interactive 3D visualization dashboard for monitoring Unitree G1 and H1 robot motor temperatures in real-time. The dashboard renders the complete robot using actual STL models with dynamic temperature-based color gradients.

- **G1**: 29DOF with rubber hands
- **H1**: 19DOF humanoid robot

![G1 3D Visualizer](https://img.shields.io/badge/Status-Production-green) ![Python](https://img.shields.io/badge/Python-3.8+-blue) ![License](https://img.shields.io/badge/License-MIT-yellow)

## ✨ Features

- **🤖 Full 3D Robot Model**: Renders the complete G1 robot using actual STL mesh files from URDF
- **🌡️ Real-time Temperature Visualization**: Color-coded temperature gradients (blue = cold 30°C, red = hot 120°C)
- **🦾 Live Position Tracking**: Real-time motor position updates when running on the actual robot
  - Toggle positions on/off with the "Show Positions" button
  - Visualize actual joint angles in the 3D model
  - View position data in both degrees and radians in the motor info panel
- **🎮 Interactive Controls**: 
  - Orbit, zoom, and pan the 3D view
  - Click on robot parts to see detailed motor information
  - Auto-rotation mode
  - Wireframe toggle
  - Position visualization toggle
- **📊 Live Statistics**: Real-time min/max/average temperature tracking
- **🎨 Modern UI**: Glassmorphism design with smooth animations
- **⚡ WebSocket Updates**: Real-time data streaming from the robot
- **🌐 Offline Support**: Works without internet - all dependencies served locally

## 🎬 Demo

The visualization displays all motors of the robot with:
- **G1**: 29 motors (legs, torso, arms with full wrist articulation)
- **H1**: 19 motors (legs, torso, arms without wrist joints)
- **Temperature Monitoring**:
  - Surface temperature (external housing)
  - Winding temperature (internal coil - typically hotter)
  - Average temperature with smooth color gradients
- **Live Position Tracking** (when connected to real robot):
  - Real-time joint angle visualization
  - Accurate kinematic representation of robot pose
  - Position data displayed in degrees and radians
- **Interactive Features**:
  - Click on any robot part for detailed motor information
  - Toggle position visualization on/off
  - Auto-rotation and wireframe modes

## 📋 Prerequisites

- Python 3.8 or higher
- Unitree G1 or H1 robot (or test mode for development)
- Network connection to robot (for live data)

## 🚀 Installation

### 1. Clone the Repository

```bash
git clone https://github.com/Autodiscovery/Unitree-G1-temperature-monitor
cd unitree-g1-temperature-monitor
```

### 2. Install Python Dependencies

Choose one of the following methods:

#### Option A: Using uv (Fast, Modern)

[uv](https://github.com/astral-sh/uv) is a fast Python package installer and resolver. If you don't have it installed:

```bash
# Install uv (if not already installed)
curl -LsSf https://astral.sh/uv/install.sh | sh

```bash
uv sync
```

#### Option B: Using pip (Traditional)

```bash
pip install -r requirements.txt
```


### 3. Install Unitree SDK2 Python

The Unitree SDK2 Python library is required to connect to the G1 or H1 robot:

```bash
# Clone the Unitree SDK2 Python repository
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd unitree_sdk2_python

# Install the SDK (choose one method)
# Using pip:
pip install -e .

# OR using uv:
uv pip install -e .

cd ..
```

**Note**: Make sure you have the correct network interface configured to communicate with your robot.

### 4. Assets Included

✅ **All robot assets are included in this package!**

The visualizer comes with:
- **G1 Robot**:
  - URDF file: `assets/g1/g1_29dof_rev_1_0.urdf` (29DOF with rubber hands)
  - STL meshes: `assets/g1/meshes/*.STL` (69 mesh files)
- **H1 Robot**:
  - URDF file: `assets/h1/h1.urdf` (19DOF humanoid)
  - STL meshes: `assets/h1/meshes/*.STL` (mesh files)
- JavaScript libraries: `assets/js/` (Three.js, Socket.IO, OrbitControls - for offline use)

No internet connection or additional asset downloads required - everything is ready to use!

## 🎯 Usage

### Quick Start (Test Mode)

Test the G1 visualizer with simulated data (no robot connection needed):

```bash
python test_dashboard_3d.py
```

Then open your browser to: **http://localhost:8081**

### Production Mode (Real Robot)


Connect to a real G1/H1 robot:

```bash
python dashboard_3d.py --robot <robot_type> --interface <network_interface>
```

Replace `<robot_type>` with the robot type - e.g. `g1`, `h1`). 
Replace `<network_interface>` with your network interface name (e.g., `en0`, `eth0`, `enp3s0`).


Examples:
```bash
python dashboard_3d.py --robot g1 --interface en0
python dashboard_3d.py --robot h1 --interface en0
```

Then open your browser to: **http://localhost:8081**


## 🎮 Controls

| Action | Control |
|--------|---------|
| **Rotate Camera** | Left mouse button + drag |
| **Pan Camera** | Right mouse button + drag |
| **Zoom** | Mouse scroll wheel |
| **Select Motor** | Click on robot part |
| **Auto-Rotate** | Toggle button in controls panel |
| **Show Positions** | Toggle live position updates (ON by default) |
| **Reset View** | Reset camera button |
| **Wireframe Mode** | Toggle wireframe button |

## 🌡️ Temperature Color Scale

The visualization uses a smooth gradient to represent motor temperatures:

| Temperature | Color | Status |
|------------|-------|--------|
| 30°C | 🔵 Blue | Cold / Idle |
| 45°C | 🟢 Green | Normal |
| 60°C | 🟡 Yellow | Warm |
| 75°C | 🟠 Orange | Hot |
| 90°C+ | 🔴 Red | Very Hot |
| 120°C | 🔴 Deep Red | Critical |

## 🦾 Live Position Tracking

When connected to a real G1 robot, the dashboard displays live motor positions in real-time:

### How It Works
- Motor position data (joint angles) is streamed via WebSocket alongside temperature data
- The 3D model's joints are updated in real-time to match the robot's actual pose
- Each joint rotates around its defined axis according to the URDF kinematic structure
- Position updates can be toggled on/off without affecting temperature visualization

### Features
- **Real-time Visualization**: See the robot's exact pose as it moves
- **Accurate Kinematics**: Uses URDF joint definitions for precise positioning
- **Toggle Control**: Enable/disable position updates with the "Show Positions" button (ON by default)
- **Detailed Information**: Click any motor to view position in both degrees and radians
- **Smooth Updates**: Quaternion-based rotations for smooth, artifact-free joint movements

### Use Cases
- Monitor robot pose during teleoperation
- Verify joint positions during autonomous tasks
- Debug motion planning and control
- Visualize robot configuration in real-time
- Educational demonstrations of robot kinematics

**Note**: Position tracking requires connection to a real robot. In test mode, only temperature simulation is available.


## 📁 Project Structure

```
unitree-g1-temperature-monitor/
├── dashboard_3d.py          # Main application
├── config_g1.py                # G1 configuration and motor mappings
├── config_h1.py             # H1 configuration and motor mappings
├── templates/
│   ├── index_g1.html        # G1 3D visualization frontend
│   └── index_h1.html        # H1 3D visualization frontend
├── assets/
│   ├── js/                  # Local JavaScript libraries (offline support)
│   │   ├── socket.io.min.js
│   │   ├── three.min.js
│   │   ├── STLLoader.js
│   │   └── OrbitControls.js
│   ├── g1/
│   │   ├── g1_29dof_rev_1_0.urdf    # G1 URDF file (29DOF, from Unitree)
│   │   └── meshes/                   # G1 STL mesh files (69 files, from Unitree)
│   └── h1/
│       ├── h1.urdf                   # H1 URDF file (19DOF, from Unitree)
│       └── meshes/                   # H1 STL mesh files (from Unitree)
├── requirements.txt         # Python dependencies
├── README.md               # This file
├── INSTALL.md              # Quick installation guide
└── PACKAGE.md              # Package overview
```

## 🔧 Technical Details

### Backend (Python/Flask)
- **Flask**: Web server framework
- **Flask-SocketIO**: Real-time WebSocket communication
- **unitree_sdk2py**: Robot data interface
  - Subscribes to `rt/lowstate` channel for motor data
  - Extracts temperature (surface & winding) and position (q) data
  - Streams data to frontend via WebSocket
- Serves STL files and URDF from assets directory
- Provides motor-to-mesh mapping API
- Runs on port 8081

### Frontend (JavaScript/Three.js)
- **Three.js**: 3D rendering engine (served locally)
- **STLLoader**: Loads robot mesh files (served locally)
- **OrbitControls**: Interactive camera controls (served locally)
- **Socket.IO**: Real-time data updates (served locally)
- URDF parsing for kinematic tree construction
- Dynamic material coloring based on temperature
- **Live Position Updates**: 
  - Quaternion-based joint rotations
  - Respects URDF joint axes and types
  - Smooth real-time position tracking
- Raycasting for mesh selection
- **Offline capable**: All JavaScript dependencies bundled locally

### Motor-to-Mesh Mapping

#### G1 Robot (29 motors)
- **Legs (0-11)**: Hip (yaw/roll/pitch), knee, ankle (pitch/roll)
- **Torso (12-14)**: Waist yaw/roll/pitch
- **Arms (15-28)**: Shoulder (pitch/roll/yaw), elbow, wrist (roll/pitch/yaw)

Note: Hand palm links are structural components without motors/temperature sensors.

#### H1 Robot (19 motors)
- **Legs (0-9)**: Hip (yaw/roll/pitch), knee, ankle
- **Torso (10)**: Torso joint
- **Arms (11-18)**: Shoulder (pitch/roll/yaw), elbow

Note: H1 has simpler hands without wrist articulation, and a single torso joint instead of waist yaw/roll/pitch.

## 🐛 Troubleshooting

### STL Files Not Loading
- Check browser console for errors
- Verify the `assets/g1/meshes/` directory exists (should be included in package)
- Ensure file permissions allow reading

### No Temperature Data
- Check robot connection and network interface
- Verify `unitree_sdk2py` is installed correctly
- Try test mode first: `python test_dashboard_3d.py`
- Check that the robot is powered on and accessible

### Performance Issues
- Close other applications to free up resources
- Disable auto-rotate mode
- Use wireframe mode for better performance
- Reduce browser window size

### Connection Issues
- Ensure correct network interface is specified
- Check firewall settings
- Verify robot IP address is reachable
- Check that port 8081 is not already in use

## 🔒 Network Configuration

The dashboard communicates with the G1/H1 robot over the network. Ensure:
1. Your computer is connected to the same network as the robot
2. The correct network interface is specified when running
3. Firewall allows connections on port 8081
4. The Unitree SDK2 is properly configured

### Environment Variables (Optional)

For enhanced security, you can set a custom Flask secret key:

```bash
export FLASK_SECRET_KEY="your-secret-key-here"
```

If not set, a random secret key will be generated automatically on each startup.

## 📝 Notes

- **The dashboards ** run on port **8081**
- **Position data** includes joint angles in radians (converted to degrees in UI)
- The 3D model uses the official G1 URDF structure
- Temperature data includes both surface and winding temperatures
- Color gradients are interpolated smoothly for visual appeal
- All motors are monitored simultaneously (29 for G1, 19 for H1)
- **Live position tracking** is enabled by default when connected to a real robot
- Position visualization can be toggled on/off independently of temperature monitoring

## 📧 Support

For issues or questions:
1. Check the troubleshooting section above
2. Review the browser console for errors
3. Ensure all dependencies are installed correctly
4. Verify robot connectivity

## 🙏 Acknowledgments

- Built with [Three.js](https://threejs.org/) for 3D rendering
- Uses [Flask](https://flask.palletsprojects.com/) and [Socket.IO](https://socket.io/) for real-time communication
- Integrates with [Unitree SDK2 Python](https://github.com/unitreerobotics/unitree_sdk2_python)
- **Robot assets** (URDF and STL mesh files) are provided by [Unitree Robotics](https://www.unitree.com/) as part of the G1 robot package

---
