from robot_arm_system import (
    Operator, RobotController, ConveyorSystem,
    JobSpec, Pose, RobotEvent
)


# Setup

DIVIDER = "─" * 60


def section(title: str) -> None:
    print(f"\n{DIVIDER}")
    print(f"  {title}")
    print(DIVIDER)


def make_system() -> tuple[RobotController, Operator, ConveyorSystem]:
    rc       = RobotController()
    conveyor = ConveyorSystem()
    op       = Operator(rc)

    rc.conveyor = conveyor
    rc.safety.attach_conveyor(conveyor)

    conveyor.notify_part_approach(rc.on_part_approach)

    return rc, op, conveyor


# Scenario 1 – single successful job

def demo_single_job() -> None:
    section("Scenario 1: single successful job")

    rc, op, conveyor = make_system()

    rc.vision.detected_objects = [Pose(0.4, 0.1, 0.0)]

    job = JobSpec(
        job_id    = "JOB-001",
        pick_pose = Pose(0.4, 0.1, 0.0),
        place_pose= Pose(0.8, 0.5, 0.0),
    )

    print(f"[Operator] loading {job.job_id}")
    op.load_job(job)

    print(f"\nFinal state : {rc.state.name}")
    print(f"Current pose: {rc.current_pose}")
    print(f"Conveyor    : {conveyor.status}")


# Scenario 2 – two queued jobs run back-to-back

def demo_queued_jobs() -> None:
    section("Scenario 2: two queued jobs")

    rc, op, conveyor = make_system()

    jobs = [
        JobSpec("JOB-002", Pose(0.3, 0.2, 0.0), Pose(0.7, 0.6, 0.0)),
        JobSpec("JOB-003", Pose(0.5, 0.3, 0.0), Pose(0.9, 0.4, 0.0)),
    ]

    rc.vision.detected_objects = [j.pick_pose for j in jobs]

    for job in jobs:
        print(f"[Operator] queuing {job.job_id}")
        op.load_job(job)

    print(f"\nFinal state  : {rc.state.name}")
    print(f"Queue length : {len(rc.task_queue)}")


# Scenario 3 – simulated grip failure → retries → error → reset

def demo_grip_failure() -> None:
    section("Scenario 3: grip failure → error → operator reset")

    rc, op, conveyor = make_system()

    rc.gripper.measure_force = lambda: 0.0

    rc.vision.detected_objects = [Pose(0.4, 0.1, 0.0)]

    job = JobSpec("JOB-004", Pose(0.4, 0.1, 0.0), Pose(0.8, 0.5, 0.0))

    print("[Operator] loading job with bad gripper")
    op.load_job(job)

    print(f"\nState after failure : {rc.state.name}")

    print("[Operator] acknowledging error (reset)")
    op.acknowledge_error()

    print(f"State after reset   : {rc.state.name}")


# Scenario 4 – emergency stop mid-job

def demo_estop() -> None:
    section("Scenario 4: emergency stop mid-job")

    rc, op, conveyor = make_system()

    original_execute = rc.planner.execute_trajectory

    def execute_then_estop(traj):
        result = original_execute(traj)

        if rc.state.name == "MOVING_TO_PICK_POSITION":
            print("[Safety] E-STOP engaged!")
            rc.handle_event(RobotEvent.ESTOP)
        return result

    rc.planner.execute_trajectory = execute_then_estop
    rc.vision.detected_objects    = [Pose(0.4, 0.1, 0.0)]

    job = JobSpec("JOB-005", Pose(0.4, 0.1, 0.0), Pose(0.8, 0.5, 0.0))

    print("[Operator] loading job")
    op.load_job(job)

    print(f"\nState after e-stop  : {rc.state.name}")
    print(f"Safety emergency    : {rc.safety.emergency_stop}")
    print(f"Conveyor status     : {conveyor.status}")

    print("[Safety] clearing e-stop, operator resets")
    rc.safety.clear_estop()
    op.acknowledge_error()

    print(f"State after reset   : {rc.state.name}")


# Entry point

if __name__ == "__main__":
    demo_single_job()
    demo_queued_jobs()
    demo_grip_failure()
    demo_estop()

    print(f"\n{DIVIDER}")
    print("  All scenarios complete.")
    print(DIVIDER)
