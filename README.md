# Robot Arm System – Exercise 3

Python implementation of the pick-and-place robot arm

## Files

```
robot_arm_system/
├── robot_arm_system.py
├── main.py
├── README.md
├── DEVIATIONS.md
└── FEEDBACK.md
```

## Running it

```bash
cd robot_arm_system
python main.py
```

Four scenarios run in sequence: a single successful job, two queued jobs, a grip failure that exhausts retries and gets reset by the operator, and an emergency stop mid-move.

## Class structure

`RobotController` is the central coordinator and runs the state machine. It owns `KinematicsModule`, `MotionPlanner`, `VisionSystem`, `Gripper`, and `SafetyManager` by composition, and holds an external reference to `ConveyorSystem`. `Operator` is the external actor that loads jobs and acknowledges errors.

See `DEVIATIONS.md` for places where the code differs from the UML drawn in class.
