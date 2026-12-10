# Robot Arm System

A Python simulation of a pick-and-place robot arm. Models the full control stack — kinematics, motion planning, vision, gripping, safety, and conveyor — coordinated by a state-machine-driven controller.

The focus of this project is the system architecture and the state-machine design. Kinematics, vision and hardware are simulated with simple stubs (for example, inverse kinematics returns placeholder joint angles).

---

## Architecture

```
Operator
  loadJob(jobSpec)  →  RobotController
  acknowledgeError() →  RobotController

RobotController
  KinematicsModule   compute_ik / compute_fk
  MotionPlanner      plan_trajectory → execute_trajectory → approach_and_hold / release_grip
  VisionSystem       capture_image → detect_part
  Gripper            close_grip / open_grip / retry_grip / measure_force
  SafetyManager      check_safe / monitor_safety / engage_estop / clear_estop

RobotController
  ConveyorSystem     start_conveyor / stop_conveyor / notify_part_approach / update_status

SafetyManager  →  ConveyorSystem
ConveyorSystem →  RobotController  on_part_approach(pose)  via callback
```

---

## State Machine

```
Idle
  ↓ start()
DetectingObject          [noObjectDetected] → loops
  ↓ [objectDetected]
MovingToPickPosition     [movementFailed] → Error
  ↓ [reachedPickPose]
PickingObject            [gripFailed, retries exhausted] → Error
  ↓ [gripOK]
MovingToPlacePosition    [movementFailed] → Error
  ↓ [reachedPlacePose]
PlacingObject            [releaseFailed] → Error
  ↓ [releaseOK]
ReturningHome
  ↓ [reachedHome]
Idle  (loop if more jobs in queue)

stop()  from any state  →  Stopped  →  reset()  →  Idle
Error                   →  reset()  →  Idle
```

Safety is polled every cycle. Any violation immediately transitions to Error.

---

## Files

| File | Purpose |
|------|---------|
| `robot_arm_system.py` | Full implementation — all classes and state machine |
| `main.py` | Four demo scenarios |
| `test_robot_arm.py` | Tests for the main scenarios, including the emergency stop |
| `diagrams/state_machine.mermaid` | State machine diagram source |
| `diagrams/sequence_diagram.mermaid` | Pick-and-place sequence diagram source |
| `diagrams/class_diagram.mermaid` | Class diagram source |

---

## Running

```bash
python main.py
```

Four scenarios run in sequence:

| Scenario | What it tests |
|----------|--------------|
| Single successful job | Full happy path from Idle → back to Idle |
| Two queued jobs | Back-to-back execution from the task queue |
| Grip failure | Retries up to `MAX_GRIP_RETRIES`, then Error → operator reset |
| Emergency stop | E-stop mid-move, conveyor halted, safety cleared, then reset |

Run the tests with:

```bash
pip install pytest
python -m pytest
```

---

## Diagrams

### State Machine

```mermaid
---
title: RobotController – State Machine
---
stateDiagram-v2

    [*] --> Idle

    state Idle {
        [*] --> waiting
        waiting : entry / currentPose = HOME\ndo / waiting for start()
    }

    state DetectingObject {
        [*] --> scanning
        scanning : entry / captureImage()\ndo / detectPart()
    }

    state MovingToPickPosition {
        [*] --> moving_pick
        moving_pick : entry / planTrajectory(pickPose)\ndo / executeTrajectory()
    }

    state PickingObject {
        [*] --> gripping
        gripping : entry / closeGripper()\ndo / measureForce()
    }

    state MovingToPlacePosition {
        [*] --> moving_place
        moving_place : entry / planTrajectory(placePose)\ndo / executeTrajectory()
    }

    state PlacingObject {
        [*] --> releasing
        releasing : entry / openGripper()
    }

    state ReturningHome {
        [*] --> homing
        homing : entry / planTrajectory(HOME)\ndo / executeTrajectory()
    }

    state Stopped {
        [*] --> halted
        halted : entry / stopAll()\ndo / system stopped
    }

    state Error {
        [*] --> fault
        fault : entry / stopAll()\ndo / logError()\nexit / notifyOperator()
    }

    Idle                    --> DetectingObject        : start()
    DetectingObject         --> DetectingObject        : [noObjectDetected]
    DetectingObject         --> MovingToPickPosition   : [objectDetected]
    MovingToPickPosition    --> PickingObject           : [reachedPickPose]
    PickingObject           --> MovingToPlacePosition  : [gripOK]
    MovingToPlacePosition   --> PlacingObject          : [reachedPlacePose]
    PlacingObject           --> ReturningHome          : [releaseOK]
    ReturningHome           --> Idle                   : [reachedHome]

    MovingToPickPosition    --> Error                  : [movementFailed]
    PickingObject           --> Error                  : [gripFailed]
    MovingToPlacePosition   --> Error                  : [movementFailed]
    PlacingObject           --> Error                  : [releaseFailed]

    Idle                    --> Stopped                : stop()
    DetectingObject         --> Stopped                : stop()
    MovingToPickPosition    --> Stopped                : stop()
    PickingObject           --> Stopped                : stop()
    MovingToPlacePosition   --> Stopped                : stop()
    PlacingObject           --> Stopped                : stop()
    ReturningHome           --> Stopped                : stop()

    Stopped --> Idle : reset()
    Error   --> Idle : reset()

    Error --> [*]
```

### Sequence

```mermaid
---
title: Robot Arm – Pick-and-Place Sequence
---
sequenceDiagram
    actor Operator
    participant RC  as RobotController
    participant SM  as SafetyManager
    participant CS  as ConveyorSystem
    participant VS  as VisionSystem
    participant MP  as MotionPlanner
    participant KM  as KinematicsModule
    participant GR  as Gripper

    Operator ->> RC : loadJob(jobSpec)
    RC       ->> SM : checkSafe()
    SM      -->> RC : safe = true
    RC       ->> CS : startConveyor()

    loop [for each part]
        CS ->> RC : notifyPartApproach(partPose)
        RC  ->> VS : captureImage()
        RC  ->> VS : detectPart()
        VS -->> RC : partPose

        alt [safe to pick]
            RC  ->> MP : planTrajectory(pickPose)
            MP  ->> KM : computeIK(pickPose)
            KM -->> MP : jointTrajectory
            RC  ->> SM : preMotionCheck()
            SM -->> RC : ok
            RC  ->> MP : executeTrajectory(jointTrajectory)
            MP  ->> GR : approachAndHold()
            GR -->> RC : gripConfirmed
            RC  ->> MP : planTrajectory(placePose)
            MP  ->> KM : computeIK(placePose)
            KM -->> MP : placeTrajectory
            RC  ->> MP : executeTrajectory(placeTrajectory)
            MP  ->> GR : releaseGrip()
            GR -->> RC : releaseConfirmed
            RC  ->> CS : updateStatus(partPlaced)

        else [grip failure]
            loop [retries < MAX_RETRIES]
                RC ->> GR : retryGrip()
                GR -->> RC : gripResult
            end
            alt [retries exceeded]
                RC -->> RC  : notify(gripFailure)
                RC  ->> RC  : transitionTo(Error)
            end
        end

        par [periodic checks]
            RC  ->> SM : monitorSafety()
            SM -->> RC : ok / violation
            Note over RC,SM : if violation → transitionTo(Error)
        end
    end

    RC -->> Operator : jobProgress(update)
```

### Class Diagram

```mermaid
---
title: Robot Arm System – Class Diagram
---
classDiagram
    direction TB

    class Operator {
        +loadJob(jobSpec : JobSpec) void
        +acknowledgeError() void
    }

    class RobotController {
        -state : RobotState
        -currentPose : Pose
        -taskQueue : List~JobSpec~
        +startTask(task : JobSpec) void
        +abortTask() void
        +handleEvent(event : str) void
    }

    class KinematicsModule {
        -jointAngles : JointAngles
        -endEffectorPose : Pose
        +computeIK(targetPose : Pose) JointAngles
        +computeFK(jointAngles : JointAngles) Pose
    }

    class MotionPlanner {
        -trajectory : List~JointAngles~
        -speedLimits : dict
        +planTrajectory(targetPose : Pose) List~JointAngles~
        +executeTrajectory(traj : List~JointAngles~) bool
    }

    class VisionSystem {
        -cameraFeed : Frame
        -detectedObjects : List~Pose~
        +captureImage() void
        +detectPart() Pose
    }

    class Gripper {
        -gripState : str
        -forceLimit : float
        +closeGrip() bool
        +openGrip() bool
        +measureForce() float
    }

    class SafetyManager {
        -emergencyStop : bool
        -safetyZones : List~Zone~
        +checkSafe() bool
        +engageEStop() void
        +clearEStop() void
    }

    class ConveyorSystem {
        -speed : float
        -status : str
        +startConveyor(speed : float) void
        +stopConveyor() void
        +notifyPartApproach(callback : Callable) void
    }

    Operator --> RobotController : loadJob()
    RobotController *-- KinematicsModule
    RobotController *-- MotionPlanner
    RobotController *-- VisionSystem
    RobotController *-- Gripper
    RobotController *-- SafetyManager
    RobotController --> ConveyorSystem : startConveyor() / stopConveyor()
    SafetyManager --> ConveyorSystem : stopConveyor()
```

---
