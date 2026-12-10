ArduPilot SITL + MuJoCo + QGroundControl + Rose

A development environment for simulating autonomous drones using ArduPilot, MuJoCo, MAVLink, QGroundControl, and the Rose node framework.

Operating system: Ubuntu 24.04 LTS
Architecture: x86_64
Autopilot: ArduPilot ArduCopter SITL
Physics simulator: MuJoCo
Ground control station: QGroundControl
Communication protocol: MAVLink
Future autonomy framework: Rose

1. Project Architecture

The intended architecture is:

text
                  QGroundControl
                         |
                    MAVLink UDP
                         |
                         v
                  ArduCopter SITL
                         |
                 JSON UDP Interface
                         |
                         v
                    MuJoCo
                 Physics Simulation
                         |
                  Simulated Drone


                    Rose Nodes
                         |
                    MAVLink API
                         |
              +----------+----------+
              |                     |
              v                     v
        ArduCopter SITL        ArduRover SITL
              |                     |
          Simulated UAV        Ground Vehicle


The responsibilities are divided as follows:

Component	Responsibility
ArduPilot	Flight controller, stabilization, flight modes, navigation
MuJoCo	Physical simulation of the drone
JSON Bridge	Exchanges simulated sensor data and motor outputs
MAVLink	Communication between autopilot, ground station, and autonomy software
QGroundControl	Vehicle monitoring, manual control, mission planning
Rose	Computer vision, autonomous actions, data processing, coordination

The goal is to keep the autonomy software independent of the underlying physical vehicle.

2. System Requirements

Recommended environment:

Ubuntu 24.04 LTS
x86_64 processor
Python 3
Git
C++ compiler and build tools
OpenGL-compatible graphics environment
Internet connection

The following directory structure is used:

text
/home/victor/
│
├── ardupilot/
│   ├── ArduCopter/
│   └── Tools/
│
├── mujoco-sitl/
│   ├── .venv/
│   ├── mujoco_sitl_bridge.py
│   └── quadcopter.xml
│
└── Downloads/
    └── QGroundControl.AppImage


Adjust paths if installing under a different username.

3. Install System Dependencies

Update Ubuntu:

bash
sudo apt update
sudo apt upgrade -y


Install the general development dependencies:

bash
sudo apt install -y \
    git \
    git-lfs \
    build-essential \
    cmake \
    ninja-build \
    pkg-config \
    python3 \
    python3-pip \
    python3-venv \
    python3-dev \
    python3-pexpect \
    python3-future \
    python3-matplotlib \
    python3-opencv \
    python3-yaml \
    python3-serial \
    python3-numpy \
    python3-scipy \
    libxml2-dev \
    libxslt1-dev \
    libffi-dev \
    libssl-dev


Install additional utilities:

bash
sudo apt install -y \
    curl \
    wget \
    unzip \
    nano \
    net-tools


Verify Python:

bash
python3 --version


Verify Git:

bash
git --version

4. Install ArduPilot

Clone the ArduPilot repository:

bash
cd ~
git clone https://github.com/ArduPilot/ardupilot.git


Enter the repository:

bash
cd ~/ardupilot


Initialize its submodules:

bash
git submodule update --init --recursive


Install ArduPilot's Ubuntu dependencies:

bash
Tools/environment_install/install-prereqs-ubuntu.sh -y


Refresh the shell environment:

bash
. ~/.profile


Build ArduCopter SITL:

bash
cd ~/ardupilot
./waf configure --board sitl
./waf copter


The build should produce the ArduCopter SITL executable.

Verify the installation:

bash
cd ~/ardupilot/ArduCopter
../Tools/autotest/sim_vehicle.py --help


Important: sim_vehicle.py should run using a Python environment that can access the required ArduPilot dependencies.

If you previously activated the MuJoCo virtual environment, deactivate it first:

bash
deactivate


You may need to run this command only if a virtual environment is active.

5. Install MuJoCo

Create the project directory:

bash
mkdir -p ~/mujoco-sitl
cd ~/mujoco-sitl


Create a Python virtual environment:

bash
python3 -m venv .venv


Activate it:

bash
source .venv/bin/activate


Upgrade pip:

bash
pip install --upgrade pip setuptools wheel


Install MuJoCo and the numerical libraries used by the bridge:

bash
pip install mujoco numpy scipy


If the bridge imports additional Python libraries, install those dependencies as well.

Verify MuJoCo:

bash
python -c "import mujoco; print('MuJoCo installed:', mujoco.__version__)"

6. Install the MuJoCo SITL Bridge

The bridge connects MuJoCo to ArduCopter SITL.

Project files:

text
~/mujoco-sitl/
│
├── mujoco_sitl_bridge.py
├── quadcopter.xml
└── .venv/


The bridge performs the following operations:

Loads the MuJoCo XML model.
Initializes the physics simulation.
Opens a UDP socket.
Receives motor commands from ArduPilot SITL.
Converts motor PWM values into MuJoCo actuator controls.
Reads simulated position, velocity, gyroscope, and accelerometer data.
Converts coordinate conventions as required.
Sends simulated sensor information back to ArduPilot.

The current bridge uses UDP port:

text
9002


The bridge should reply to the sender's address.

The intended sensor conventions are:

Gyroscope: body-frame angular velocity in rad/s.
Accelerometer: body-frame acceleration in m/s².
Position: North-East-Down (NED).
Velocity: North-East-Down (NED).
Attitude: correctly converted quaternion.

Important: Coordinate conversions must match the actual MuJoCo model's world and body frames.

7. MuJoCo Model

The current model is:

text
~/mujoco-sitl/quadcopter.xml


The model contains:

One quadcopter rigid body.
Four motor actuators.
Gyroscope sensor.
Accelerometer sensor.
Ground plane.
Contact physics.

The current model has approximately:

text
Total mass: 1.99965 kg
Number of actuators: 4
Actuator gear: 25 N per control unit


The initial body position was changed from:

xml
<body name="quadcopter" pos="0 0 0.02">


to:

xml
<body name="quadcopter" pos="0 0 0.06">


This prevents the model from initially intersecting the floor.

Important physics limitation

The current model is a development prototype.

Its motor ordering, thrust scaling, rotor directions, torque generation, and flight dynamics have not been validated against ArduPilot's expected X-frame motor configuration.

The previous takeoff attempt resulted in uncontrolled movement and MuJoCo numerical instability.

Do not attempt takeoff using the current JSON/MuJoCo configuration until the actuator mapping and physics have been corrected and validated.

8. ArduPilot Parameters

The current parameter file is:

text
~/ardupilot/ArduCopter/mujoco.parm


Its contents:

text
FRAME_CLASS 1
FRAME_TYPE 1
SCHED_LOOP_RATE 250


Create or edit it using:

bash
nano ~/ardupilot/ArduCopter/mujoco.parm


These parameters configure the Copter frame and scheduling loop.

They do not independently validate the MuJoCo model.

9. Starting MuJoCo + ArduCopter SITL

Two terminals are required.

Terminal 1: Start MuJoCo

Navigate to the project:

bash
cd ~/mujoco-sitl


Activate the virtual environment:

bash
source .venv/bin/activate


Start the bridge:

bash
python mujoco_sitl_bridge.py


Expected output:

text
MuJoCo bridge listening on UDP 9002


The bridge should periodically print simulation information similar to:

text
ctrl=[0. 0. 0. 0.]
pos=[0. 0. 0.0399]
vel=[0. 0. 0.]


Leave this terminal running.

Terminal 2: Start ArduCopter SITL

Open another terminal.

Make sure the MuJoCo virtual environment is not active.

Navigate to ArduCopter:

bash
cd ~/ardupilot/ArduCopter


Start SITL:

bash
../Tools/autotest/sim_vehicle.py \
-v ArduCopter \
--model JSON:127.0.0.1 \
--console \
--map \
--add-param-file=/home/victor/ardupilot/ArduCopter/mujoco.parm \
-w


This starts:

ArduCopter SITL.
MAVProxy.
MAVProxy console.
MAVProxy map.
JSON simulator communication.

Expected MAVProxy output:

text
Connect tcp:127.0.0.1:5760
Loaded module console
Loaded module map
MAV>


The prompt may also show the current flight mode:

text
STABILIZE>


This is the MAVProxy command interface.

Keep this terminal open.

10. Install QGroundControl

QGroundControl is the ground control station used to monitor and interact with the simulated drone.

The official Linux distribution is available as an AppImage.

Download the Ubuntu x86_64 AppImage from:

https://qgroundcontrol.com/download/

Install dependencies:

bash
sudo apt update
sudo apt install -y \
    libfuse2 \
    libxcb-xinerama0 \
    libxkbcommon-x11-0 \
    libxcb-cursor0


Navigate to Downloads:

bash
cd ~/Downloads


Make the AppImage executable:

bash
chmod +x QGroundControl*.AppImage


Launch:

bash
./QGroundControl*.AppImage


Keep SITL running while launching QGroundControl.

11. Connect QGroundControl to SITL

MAVProxy normally forwards MAVLink telemetry to:

text
127.0.0.1:14550


Check the MAVProxy output configuration.

At the MAVProxy prompt:

text
output


Expected output:

text
1 outputs
0: 127.0.0.1:14550


If the output does not exist, add it:

text
output add 127.0.0.1:14550


QGroundControl should automatically discover the vehicle.

If necessary, create a UDP connection in QGroundControl listening on port:

text
14550


Successful connection should display:

Vehicle location.
Flight mode.
Vehicle attitude.
Battery telemetry.
Vehicle readiness.
Armed/disarmed state.

Note: QGroundControl displaying Ready does not mean the MuJoCo physics or motor configuration is flight-ready.

12. MAVProxy Commands

MAVProxy commands must be entered in the SITL terminal.

Useful commands:

Command	Purpose
status	Display vehicle status and telemetry
mode	Display available flight modes
mode STABILIZE	Select Stabilize mode
mode GUIDED	Select Guided mode
arm throttle	Arm the vehicle
disarm	Disarm the vehicle
output	Display MAVLink output destinations

For the current MuJoCo prototype, do not use the arming or takeoff commands.

Use MAVProxy primarily to inspect telemetry and verify communication.

13. MAVLink Integration

MAVLink is the communication protocol connecting ArduPilot with external applications.

The intended future architecture is:

text
Rose Application
       |
       | MAVLink
       |
       v
ArduCopter
       |
       | MAVLink routing
       |
       v
ArduRover


Rose should eventually be able to:

Read vehicle telemetry.
Monitor GPS position.
Read attitude and velocity.
Monitor flight modes.
Send autonomous navigation commands.
Request mode changes.
Communicate with another vehicle.
Coordinate UAV and UGV missions.
MAVProxy connection

The current SITL setup exposes MAVLink through MAVProxy.

The default local UDP telemetry destination is:

text
127.0.0.1:14550


MAVProxy also connects to the SITL process through:

text
127.0.0.1:5760


These are different interfaces.

QGroundControl can consume the UDP telemetry stream.

Rose can eventually connect through its own MAVLink connection.

Avoid having multiple applications compete for the same UDP endpoint. Configure separate MAVLink outputs where necessary.

UAV and UGV architecture

The intended deployment will eventually contain two autopilots:

text
              ROSE AUTONOMY
                    |
          +---------+---------+
          |                   |
          v                   v
     ARDUCOPTER           ARDUROVER
          |                   |
          v                   v
         UAV                 UGV


Each vehicle should have its own MAVLink system ID.

This allows Rose to distinguish between the aircraft and the ground vehicle and address commands to the appropriate autopilot.

14. Rose Integration

Rose is intended to provide the higher-level autonomy framework.

Its responsibilities will include:

Computer vision nodes
Camera processing.
Object detection.
Object tracking.
Visual localization.
Scene interpretation.
Action nodes
Autonomous navigation.
Vehicle coordination.
Mission execution.
Command generation.
Decision-making.
Data nodes
Sensor aggregation.
Telemetry processing.
Logging.
State estimation.
Inter-vehicle communication.

The intended relationship is:

text
              ROSE NODE FRAMEWORK
                       |
           +-----------+-----------+
           |           |           |
           v           v           v
         Vision      Actions      Data
           |           |           |
           +-----------+-----------+
                       |
                    MAVLink
                       |
             +---------+---------+
             |                   |
             v                   v
         ArduCopter          ArduRover


ArduPilot remains responsible for low-level vehicle control and stabilization.

Rose handles higher-level autonomy.

A critical requirement is an explicit authority mechanism: manual pilot input must be able to override autonomous commands, and Rose must stop sending control setpoints when authority is withdrawn.

15. Running ArduPilot Without MuJoCo

For testing QGroundControl, MAVLink, and future Rose integration independently of the MuJoCo physics model, use ArduPilot's built-in SITL simulator.

First stop the MuJoCo bridge and any previous SITL instance.

Then open a terminal:

bash
cd ~/ardupilot/ArduCopter


Run:

bash
../Tools/autotest/sim_vehicle.py \
-v ArduCopter \
--console \
--map \
-w


Notice that this command does not contain:

text
--model JSON:127.0.0.1


It also does not load:

text
mujoco.parm


This is a separate simulation configuration.

It is useful for developing and testing:

QGroundControl connectivity.
MAVLink telemetry.
Flight-mode selection.
Manual control interfaces.
Rose communication.
Autonomous command interfaces.

The built-in simulator is separate from the MuJoCo physics model.

16. Troubleshooting
Problem: ModuleNotFoundError: No module named pexpect

The ArduPilot Python environment cannot find pexpect.

Install it:

bash
sudo apt install python3-pexpect


If the terminal shows:

text
(.venv)


deactivate the virtual environment:

bash
deactivate


Test:

bash
python3 -c "import pexpect; print('pexpect OK')"

Problem: MuJoCo bridge cannot start

Activate the correct environment:

bash
cd ~/mujoco-sitl
source .venv/bin/activate


Check the installation:

bash
python -c "import mujoco; print(mujoco.__version__)"

Problem: Address already in use

Another process may already be using UDP port 9002.

Check:

bash
sudo ss -lunp | grep 9002


Stop the previous bridge process before starting another instance.

Problem: QGroundControl does not connect

Check the MAVProxy output:

text
output


Add the UDP output if necessary:

text
output add 127.0.0.1:14550


Verify that SITL is still running.

Problem: MAVProxy says Connection refused

This usually means the SITL process has stopped or its TCP endpoint is no longer available.

Check whether the SITL process is still running.

Restart SITL if necessary.

Problem: MuJoCo vehicle flips or moves uncontrollably

Stop the simulation.

Do not attempt another takeoff.

Possible causes include:

Incorrect motor ordering.
Incorrect thrust direction.
Incorrect motor torque directions.
Incorrect force scaling.
Incorrect coordinate transformations.
Incorrect sensor interpretation.
Unstable simulation parameters.

The current model previously exhibited this behavior and requires further development.

17. Stopping Everything

Stop each application independently.

MuJoCo

In its terminal:

text
Ctrl+C

ArduPilot SITL / MAVProxy

In its terminal:

text
Ctrl+C

QGroundControl

Close the application normally.

Do not leave old SITL or bridge processes running when restarting the environment.

18. Current Development Status
Component	Status
Ubuntu 24.04	Installed
ArduPilot source	Cloned
ArduCopter SITL	Built successfully
MAVProxy	Working
MuJoCo	Installed
MuJoCo XML model	Loads successfully
Four actuators	Present
JSON bridge	Communicates with SITL
Sensor conversion	Implemented, requires further validation
QGroundControl	Installed and connected
MAVLink telemetry	Working
QGC vehicle display	Working
MuJoCo flight dynamics	Not validated
Motor mapping	Not validated
Autonomous Rose integration	Future development
ArduRover integration	Future development
19. Recommended Development Roadmap

The project should develop in the following order.

Phase 1 — Autopilot infrastructure
Install Ubuntu development dependencies.
Clone ArduPilot.
Build ArduCopter SITL.
Start MAVProxy.
Connect QGroundControl.
Phase 2 — Physics simulation
Install MuJoCo.
Create quadcopter XML.
Create Python bridge.
Establish UDP communication.
Exchange simulated sensor information.
Validate coordinate transformations.
Validate motor ordering.
Validate thrust and torque.
Validate flight dynamics.
Phase 3 — Ground control
Connect QGroundControl.
Display vehicle position.
Receive telemetry.
Validate joystick/manual input.
Validate flight-mode transitions.
Validate manual override behavior.
Phase 4 — Rose integration
Establish MAVLink communication from Rose.
Read telemetry from ArduCopter.
Implement command interfaces.
Integrate computer vision nodes.
Integrate autonomous action nodes.
Implement autonomy/manual authority management.
Phase 5 — UAV/UGV coordination
Start ArduRover SITL.
Configure separate vehicle system IDs.
Connect Rose to both autopilots.
Establish inter-vehicle communication.
Implement UAV-to-UGV coordination.
Test autonomous mission workflows.
20. Quick Startup Reference

These are the commands to remember.

A. Start MuJoCo

Terminal 1:

bash
cd ~/mujoco-sitl
source .venv/bin/activate
python mujoco_sitl_bridge.py

B. Start ArduCopter with MuJoCo

Terminal 2:

bash
cd ~/ardupilot/ArduCopter

../Tools/autotest/sim_vehicle.py \
-v ArduCopter \
--model JSON:127.0.0.1 \
--console \
--map \
--add-param-file=/home/victor/ardupilot/ArduCopter/mujoco.parm \
-w


Do not attempt takeoff with the current unvalidated MuJoCo model.

C. Start ArduCopter without MuJoCo

For independent MAVLink and QGroundControl development:

bash
cd ~/ardupilot/ArduCopter

../Tools/autotest/sim_vehicle.py \
-v ArduCopter \
--console \
--map \
-w

D. Start QGroundControl
bash
cd ~/Downloads
./QGroundControl*.AppImage

E. Check MAVProxy outputs

At the MAV> prompt:

text
output


Expected:

text
127.0.0.1:14550

Final Project Objective

The long-term objective is a modular autonomous robotics environment.

ArduPilot provides reliable low-level control for both aerial and ground vehicles.

MuJoCo provides a physics environment for testing simulated vehicles.

MAVLink provides the communication layer.

QGroundControl provides manual supervision and mission management.

Rose provides the higher-level autonomy framework, including computer vision, decision-making, actions, and data processing.

The eventual system should support:

Manual drone operation.
Autonomous drone operation.
Ground vehicle operation.
UAV-to-UGV communication.
Multi-vehicle coordination.
Computer vision-based autonomy.
Simulation and testing before deployment on physical vehicles.

The central design principle is that the same Rose autonomy software should be able to interact with simulated and physical ArduPilot-controlled vehicles through a consistent MAVLink interface.
