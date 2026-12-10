from main import make_system
from robot_arm_system import JobSpec, Pose, RobotEvent, RobotState


def job(job_id="JOB"):
    return JobSpec(job_id, Pose(0.4, 0.1, 0.0), Pose(0.8, 0.5, 0.0))


def test_single_job_returns_to_idle():
    rc, op, conveyor = make_system()
    rc.vision.detected_objects = [Pose(0.4, 0.1, 0.0)]
    op.load_job(job())
    assert rc.state is RobotState.IDLE
    assert rc.current_pose == rc.HOME
    assert rc.task_queue == []


def test_grip_failure_goes_to_error_and_reset_recovers():
    rc, op, conveyor = make_system()
    rc.gripper.measure_force = lambda: 0.0
    rc.vision.detected_objects = [Pose(0.4, 0.1, 0.0)]
    op.load_job(job())
    assert rc.state is RobotState.ERROR
    op.acknowledge_error()
    assert rc.state is RobotState.IDLE


def test_estop_during_motion_never_leaves_error():
    rc, op, conveyor = make_system()
    visited = []
    original_go = rc._go

    def record(state):
        visited.append(state)
        original_go(state)

    rc._go = record
    original_execute = rc.planner.execute_trajectory

    def execute_then_estop(traj):
        result = original_execute(traj)
        rc.handle_event(RobotEvent.ESTOP)
        return result

    rc.planner.execute_trajectory = execute_then_estop
    rc.vision.detected_objects = [Pose(0.4, 0.1, 0.0)]
    op.load_job(job())

    assert rc.state is RobotState.ERROR
    assert conveyor.status == "stopped"
    # after the e-stop the controller must not move on to picking
    assert RobotState.PICKING_OBJECT not in visited[visited.index(RobotState.ERROR):]
