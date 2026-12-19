Quadruped Controller

A python-based robotic control system developed as part of ENGG3600.

This repo focuses on the control system for a quadruped robot using Raspberry Pi and Moteus motor controllers.

What this does:
- Allows individual joint position control
- Configurable joint position limits
- Gait generation and phase-based/keyframe motion control
- A user interface so you can control the quadruped motors from there
- Asynchronous communication with motor controllers

Hardware used:
- Raspberry Pi 4 Model B
- mjbots pi3hat
- mjbots Moteus r4.11 motor controllers
- the quadruped itself

Software
- Python
- Moteus Python API
- Moteus pi3hat Python API

Installation
Install the required Python dependencies in requirements.txt.

I also recommend to configure the hardware (e.g. check the motors are actually powered and linked and also that their IDs, limits, etc are all set properly).

Also remember to calibrate motors and don't forget to save calibration results.

Project status
Got two legs moving so far as intended. The main architecture is there and should be easily expandable.

AI usage
I used AI to read up the moteus documentation and to help debug and write some classes.