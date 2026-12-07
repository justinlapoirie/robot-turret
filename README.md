# Autonomous Robot Turret
Description: use motion tracking system to control an auto-turret that automatically fires when the target is stationary.
Developed over multiple iterations for a collaborative Embedded Systems Project

System States
HALT (red): safe state, not reading from motion-capture, no inputs to servo
READY (green): servos reset to default pan-tilt angles, jolt was manually reloaded, system ready to go
LIVE (blue): system is live, and actively using motion-tracking data to adjust system servos
             when a target has been stationary for a period of time, tracker sends fire command, 
             nucleo board sends signal to trigger servo to shoot weapon. 
             System is autonomous as in it aims and fires the blaster on its own


# Test1 Implementation: 
- motion-tracking system utilizes stationary camera to track a selected color from camera feed
- algorithm concerts camera data into servo adjustment commands
- data sent over uart usb connection to nucleo board
- nucleoboard adjusts led brightness based on camera input

Purpose: establish functionality and connection between python script and nucleo board program
- display actual usage of data from script via LED changes

# Test2 Implementation
- motion-tracking system utilizes stationary camera to track a selected color from a camera feed
- algorithm converts camera data into servo adjustment commands
- data sent over uart usb connection to nucleo board
- nucleo board adjusts LED brightness based on camera input
- servos make adjustments based on the motion-tracking input, needs work

Purpose: test motion-tracking to servo output, servo angle reset during ready state

# Final Implementation
- motion-tracking system utilizes camera mounted to pan-tilt system in order to fire a Nerf Jolt situated on the same system
- system is controlled by servos manipulated by a microcontroller (nucleo board f401re)
- button toggles system state, microcontroller maintains connection with python script to prevent desync
- LEDs can still be used to display system state, same in prototype implementation

# Set-up Guide
1. Create Python Environment, install dependencies, add motionTracker.py to .venv (or whatever you are using)
2. In Windows: Settings --> Bluetooth and Devices --> Cameras, only have desired webcam enabled, disable others
3. Download Mbed Studio (or similar) to load RobotTurret.cpp onto microcontroller (Nucleo Board F401RE in our case)
4. Follow Breadboard setup below for electronic set-up
5. Run RobotTurret.cpp, nucleo board should be accepting input
6. Run motionTracker.py via terminal: /.venv/Scripts python.exe motionTracker.py --port COM3
7. Camera preview appears, use mouse to select target to track (if camera doesn't launch, close USB data feed in Mbed)
8. Use buttn on breadboard to control states and test device
