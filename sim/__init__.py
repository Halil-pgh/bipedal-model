"""Real-time MuJoCo simulation of the biped (built from the CAD-derived URDF).

    sim/model.py       MJCF generator: URDF masses/inertias + exact rocker soles
    sim/hardware.py    servo (DS3235 torque-speed line), IMU, foot switches
    sim/controller.py  gait state machine (firmware-portable: sensors in, angles out)
    sim/run.py         real-time viewer / headless runner (CLI)
"""
