from __future__ import annotations
from dataclasses import dataclass
from enum import Enum, auto
from typing import Callable, List, Optional

MAX_GRIP_RETRIES = 3


# Data types

@dataclass
class Pose:
    x: float
    y: float
    z: float

@dataclass
class JointAngles:
    angles: List[float]

@dataclass
class JobSpec:
    job_id: str
    pick_pose: Pose
    place_pose: Pose


# States

class RobotState(Enum):
    IDLE                     = auto()
    DETECTING_OBJECT         = auto()
    MOVING_TO_PICK_POSITION  = auto()
    PICKING_OBJECT           = auto()
    MOVING_TO_PLACE_POSITION = auto()
    PLACING_OBJECT           = auto()
    RETURNING_HOME           = auto()
    STOPPED                  = auto()
    ERROR                    = auto()

class RobotEvent(Enum):
    STOP  = auto()
    RESET = auto()
    ESTOP = auto()


# Sub-systems

class KinematicsModule:

    # Class diagram: jointAngles, endEffectorPose, computeIK(), computeFK()

    def __init__(self):
        self.joint_angles: Optional[JointAngles] = None
        self.end_effector_pose: Optional[Pose]   = None

    def compute_ik(self, target_pose: Pose) -> JointAngles: #inverse kinematics
        self.end_effector_pose = target_pose
        self.joint_angles = JointAngles([0.0] * 6)
        return self.joint_angles

    def compute_fk(self, joint_angles: JointAngles) -> Pose: #forward kinematics
        self.joint_angles = joint_angles
        self.end_effector_pose = Pose(0, 0, 0)
        return self.end_effector_pose


class MotionPlanner:

   # Class diagram : trajectory, speedLimits, planTrajectory(), executeTrajectory()


    def __init__(self, kinematics: KinematicsModule):
        self.trajectory:   List[JointAngles] = []
        self.speed_limits: dict = {"max_vel": 1.0, "max_acc": 0.5}
        self._kinematics = kinematics

    def plan_trajectory(self, target_pose: Pose) -> List[JointAngles]:
        self.trajectory = [self._kinematics.compute_ik(target_pose)]
        return self.trajectory

    def execute_trajectory(self, traj: List[JointAngles]) -> bool:
        self.trajectory = traj
        return True

    def approach_and_hold(self) -> bool:
        return True

    def release_grip(self) -> bool:
        return True


class VisionSystem:

    # Class diagram: cameraFeed, detectedObjects, captureImage(), detectPart()

    def __init__(self):
        self.camera_feed = None
        self.detected_objects: List[Pose] = []

    def capture_image(self) -> None:
        pass    # on real hardware it grabs a frame into self.camera_feed

    def detect_part(self) -> Optional[Pose]:
        return self.detected_objects[0] if self.detected_objects else None


class Gripper:

    # Class diagram: gripState, forceLimit, closeGrip(), openGrip(), measureForce()

    def __init__(self):
        self.grip_state:  str   = "open"
        self.force_limit: float = 15.0

    def close_grip(self) -> bool:
        self.grip_state = "closed"
        return self.measure_force() > 0.5   # False on real hardware if grip slips

    def open_grip(self) -> bool:
        self.grip_state = "open"
        return True

    def retry_grip(self) -> bool:
        return self.close_grip()

    def measure_force(self) -> float:
        return 5.0 if self.grip_state == "closed" else 0.0


class SafetyManager:

    # Class diagram : emergencyStop, safetyZones, checkSafe(), engageEStop(), clearEStop()


    def __init__(self):
        self.emergency_stop: bool      = False
        self.safety_zones:   List[dict] = []
        self._conveyor: Optional[ConveyorSystem] = None

    def attach_conveyor(self, conveyor: ConveyorSystem) -> None:
        self._conveyor = conveyor

    def check_safe(self) -> bool:
        return not self.emergency_stop

    def monitor_safety(self) -> str:
        return "violation" if self.emergency_stop else "ok"

    def engage_estop(self) -> None:
        self.emergency_stop = True
        if self._conveyor:
            self._conveyor.stop_conveyor()

    def clear_estop(self) -> None:
        self.emergency_stop = False


class ConveyorSystem:

    # Class diagram : speed, status, startConveyor(), stopConveyor(), notifyPartApproach()


    def __init__(self):
        self.speed:    float = 0.0
        self.status:   str   = "stopped"
        self._observers: List[Callable[[Pose], None]] = []

    def start_conveyor(self, speed: float = 0.1) -> None:
        self.speed  = speed
        self.status = "running"

    def stop_conveyor(self) -> None:
        self.speed  = 0.0
        self.status = "stopped"

    def notify_part_approach(self, callback: Callable[[Pose], None]) -> None:
        self._observers.append(callback)

    def _sensor_trigger(self, part_pose: Pose) -> None:
        for cb in self._observers:
            cb(part_pose)

    def update_status(self, msg: str) -> None:
        self.status = msg


# RobotController

class RobotController:

    HOME = Pose(0, 0, 0.5)

    def __init__(self):
        self.state         = RobotState.IDLE
        self.current_pose: Pose = self.HOME
        self.task_queue:   List[JobSpec] = []
        self._retries      = 0

        self.kinematics = KinematicsModule()
        self.planner    = MotionPlanner(self.kinematics)
        self.vision     = VisionSystem()
        self.gripper    = Gripper()
        self.safety     = SafetyManager()

        self.conveyor:  Optional[ConveyorSystem] = None
        self._operator: Optional[Operator]       = None

    def attach_operator(self, op: Operator) -> None:

        self._operator = op

    # Public API

    def start_task(self, job: JobSpec) -> None:
        self.task_queue.append(job)
        if self.state == RobotState.IDLE:
            if not self.safety.check_safe():
                self._go(RobotState.ERROR)
                return
            if self.conveyor:
                self.conveyor.start_conveyor()
            self._go(RobotState.DETECTING_OBJECT)
            self._run()

    def abort_task(self) -> None:
        self.task_queue.clear()
        if self.conveyor:
            self.conveyor.stop_conveyor()
        self._go(RobotState.ERROR)

    def handle_event(self, event: RobotEvent) -> None:
        {RobotEvent.STOP:  self._stop,
         RobotEvent.RESET: self._reset,
         RobotEvent.ESTOP: self._estop}[event]()


    #  State machine

    def _go(self, new_state: RobotState) -> None:
        print(f"{self.state.name} → {new_state.name}")
        self.state = new_state

    def _run(self) -> None:

        dispatch = {
            RobotState.DETECTING_OBJECT:         self._handle_detecting,
            RobotState.MOVING_TO_PICK_POSITION:  self._handle_moving_pick,
            RobotState.PICKING_OBJECT:           self._handle_picking,
            RobotState.MOVING_TO_PLACE_POSITION: self._handle_moving_place,
            RobotState.PLACING_OBJECT:           self._handle_placing,
            RobotState.RETURNING_HOME:           self._handle_returning,
        }

        while self.state not in (RobotState.IDLE, RobotState.STOPPED, RobotState.ERROR):
            # nothing left to do, but only stop once the arm is back home
            if not self.task_queue and self.state is not RobotState.RETURNING_HOME:
                self._go(RobotState.IDLE)
                break

            if self.safety.monitor_safety() == "violation":
                self._go(RobotState.ERROR)
                break
            handler = dispatch.get(self.state)
            if handler is None or not handler():
                break


    def _handle_detecting(self) -> bool:

        self.vision.capture_image()
        part = self.vision.detect_part()

        if part:
            self._go(RobotState.MOVING_TO_PICK_POSITION)
            return True
        return False


    def _handle_moving_pick(self) -> bool:

        job  = self.task_queue[0]
        traj = self.planner.plan_trajectory(job.pick_pose)

        ok = self.planner.execute_trajectory(traj)
        if self.state is not RobotState.MOVING_TO_PICK_POSITION:
            return False  # interrupted during the motion (e.g. e-stop)
        if ok:
            self.current_pose = job.pick_pose
            self._go(RobotState.PICKING_OBJECT)
            return True

        self._go(RobotState.ERROR)
        return False


    def _handle_picking(self) -> bool:

        self.planner.approach_and_hold()
        self._retries = 0
        ok = self.gripper.close_grip()

        while not ok and self._retries < MAX_GRIP_RETRIES:
            self._retries += 1
            ok = self.gripper.retry_grip()
        if ok:
            self._go(RobotState.MOVING_TO_PLACE_POSITION)
            return True
        self._go(RobotState.ERROR)
        return False


    def _handle_moving_place(self) -> bool:

        job  = self.task_queue[0]
        traj = self.planner.plan_trajectory(job.place_pose)

        ok = self.planner.execute_trajectory(traj)
        if self.state is not RobotState.MOVING_TO_PLACE_POSITION:
            return False  # interrupted during the motion (e.g. e-stop)
        if ok:
            self.current_pose = job.place_pose
            self._go(RobotState.PLACING_OBJECT)
            return True

        self._go(RobotState.ERROR)
        return False


    def _handle_placing(self) -> bool:

        job = self.task_queue[0]
        self.planner.release_grip()

        if self.gripper.open_grip():
            if self.conveyor:
                self.conveyor.update_status("partPlaced")

            if self._operator:
                self._operator.receive_progress(f"job '{job.job_id}' complete")

            self.task_queue.pop(0)
            self._go(RobotState.RETURNING_HOME)
            return True
        self._go(RobotState.ERROR)
        return False

    def _handle_returning(self) -> bool:
        traj = self.planner.plan_trajectory(self.HOME)
        self.planner.execute_trajectory(traj)
        self.current_pose = self.HOME
        self._go(RobotState.IDLE)

        if self.task_queue:
            self._go(RobotState.DETECTING_OBJECT)
            return True
        return False

    # Event handlers

    def _stop(self) -> None:
        if self.conveyor:
            self.conveyor.stop_conveyor()
        self._go(RobotState.STOPPED)

    def _reset(self) -> None:
        if self.state in (RobotState.STOPPED, RobotState.ERROR):
            self.task_queue.clear()
            self.gripper.open_grip()
            self._retries = 0
            self._go(RobotState.IDLE)

    def _estop(self) -> None:
        self.safety.engage_estop()
        self._go(RobotState.ERROR)

    def on_part_approach(self, part_pose: Pose) -> None:
        if self.state == RobotState.DETECTING_OBJECT:
            self.vision.detected_objects = [part_pose]
            self._run()


# Operator

class Operator:

    def __init__(self, controller: RobotController):
        self._rc = controller
        controller.attach_operator(self)

    def load_job(self, job: JobSpec) -> None:
        self._rc.start_task(job)

    def acknowledge_error(self) -> None:
        self._rc.handle_event(RobotEvent.RESET)

    def receive_progress(self, msg: str) -> None:
        print(f"[Operator] ← jobProgress: {msg}")
