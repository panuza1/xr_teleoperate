import numpy as np
import threading
import time
from enum import IntEnum

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize # dds
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import ( LowCmd_  as hg_LowCmd, LowState_ as hg_LowState) # idl for g1, h1_2
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.utils.crc import CRC

from unitree_sdk2py.idl.unitree_go.msg.dds_ import ( LowCmd_  as go_LowCmd, LowState_ as go_LowState)  # idl for h1
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_

if __name__ == "__main__" and not __package__:
    from h1_joint_limits import H1_ARM_POSITION_LIMITS, H1_JointArmIndex, h1_measured_arm_limit_error
else:
    from teleop.robot_control.h1_joint_limits import H1_ARM_POSITION_LIMITS, H1_JointArmIndex, h1_measured_arm_limit_error

import logging_mp
logger_mp = logging_mp.getLogger(__name__)

kTopicLowCommand_Debug  = "rt/lowcmd"
kTopicLowCommand_Motion = "rt/arm_sdk"
kTopicLowState = "rt/lowstate"

G1_29_Num_Motors = 35
G1_23_Num_Motors = 35
H1_2_Num_Motors = 35
H1_Num_Motors = 20
H2_Num_Motors = 35

G1_23_STATE_TIMEOUT = 5.0
G1_23_STATE_MAX_AGE = 0.5
G1_23_ARM_POSITION_LIMITS = np.array([
    [-3.0892, 2.6704], [-1.5882, 2.2515], [-2.618, 2.618],
    [-1.0472, 2.0944], [-1.972222054, 1.972222054],
    [-3.0892, 2.6704], [-2.2515, 1.5882], [-2.618, 2.618],
    [-1.0472, 2.0944], [-1.972222054, 1.972222054],
], dtype=np.float64)

class MotorState:
    def __init__(self):
        self.q = None
        self.dq = None

class G1_29_LowState:
    def __init__(self):
        self.motor_state = [MotorState() for _ in range(G1_29_Num_Motors)]

class G1_23_LowState:
    def __init__(self):
        self.motor_state = [MotorState() for _ in range(G1_23_Num_Motors)]
        self.mode_machine = None

class H1_2_LowState:
    def __init__(self):
        self.motor_state = [MotorState() for _ in range(H1_2_Num_Motors)]

class H1_LowState:
    def __init__(self):
        self.motor_state = [MotorState() for _ in range(H1_Num_Motors)]

class H2_LowState:
    def __init__(self):
        self.motor_state = [MotorState() for _ in range(H2_Num_Motors)]


def _zero_lowstate(state_cls):
    state = state_cls()
    for motor in state.motor_state:
        motor.q = 0.0
        motor.dq = 0.0
    return state


def _limit_velocity_step(current, target, velocity_limits, dt):
    current = np.asarray(current, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    velocity_limits = np.asarray(velocity_limits, dtype=np.float64)
    if (current.shape != target.shape or target.shape != velocity_limits.shape
            or not np.isfinite(current).all() or not np.isfinite(target).all()
            or not np.isfinite(velocity_limits).all() or dt <= 0
            or np.any(velocity_limits <= 0)):
        raise ValueError("invalid measured state or target for velocity limiting")
    max_delta = velocity_limits * dt
    return current + np.clip(target - current, -max_delta, max_delta)


class DataBuffer:
    def __init__(self):
        self.data = None
        self.updated_at = 0.0
        self.lock = threading.Lock()

    def GetData(self):
        with self.lock:
            return self.data

    def SetData(self, data):
        with self.lock:
            self.data = data
            self.updated_at = time.monotonic()

    def GetDataWithTimestamp(self):
        with self.lock:
            return self.data, self.updated_at

class _ArmControllerLifecycle:
    def _init_lifecycle(self):
        self._stop_event = threading.Event()
        self.publish_thread = None
        self.subscribe_thread = None

    def _fresh_valid_state(self, max_age=0.5):
        state, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
        if state is None or not 0.0 <= time.monotonic() - updated_at < max_age:
            return False
        try:
            values = np.asarray([[motor.q, motor.dq] for motor in state.motor_state], dtype=np.float64)
        except (AttributeError, TypeError, ValueError):
            return False
        return values.shape[0] >= self.expected_body_motors and np.isfinite(values).all()

    def stop(self, timeout=1.0):
        stop_event = getattr(self, "_stop_event", None)
        if stop_event is None:
            return True

        stop_event.set()
        deadline = time.monotonic() + timeout
        current_thread = threading.current_thread()
        threads = (
            getattr(self, "publish_thread", None),
            getattr(self, "subscribe_thread", None),
        )
        for thread in threads:
            if thread is not None and thread is not current_thread and thread.is_alive():
                thread.join(max(0.0, deadline - time.monotonic()))

        stopped = all(thread is None or not thread.is_alive() for thread in threads)
        if not stopped:
            logger_mp.error(f"[{type(self).__name__}] controller threads did not stop within {timeout}s.")
        return stopped

    def hold_current_position(self, max_state_age=0.5):
        """Seed a fresh measured arm pose as target; shutdown never homes implicitly."""
        snapshot, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
        age = time.monotonic() - updated_at
        if snapshot is None or not 0.0 <= age < max_state_age:
            logger_mp.error(f"[{type(self).__name__}] Cannot confirm a fresh arm hold target.")
            return False
        q = np.asarray(self.get_current_dual_arm_q(), dtype=np.float64)
        if q.shape != np.asarray(self.q_target).shape or not np.isfinite(q).all():
            logger_mp.error(f"[{type(self).__name__}] Cannot hold invalid arm joint state.")
            return False
        self.ctrl_dual_arm(q.copy(), np.zeros_like(q))
        return True

    close = stop


class G1_29_ArmController(_ArmControllerLifecycle):
    expected_body_motors = G1_29_Num_Motors
    state_timeout = 5.0

    def __init__(self, motion_mode = False, simulation_mode = False):
        self._init_lifecycle()
        logger_mp.info("Initialize G1_29_ArmController...")
        self.q_target = np.zeros(14)
        self.tauff_target = np.zeros(14)
        self.motion_mode = motion_mode
        self.simulation_mode = simulation_mode
        self.kp_high = 300.0
        self.kd_high = 3.0
        self.kp_low = 80.0
        self.kd_low = 3.0
        self.kp_wrist = 40.0
        self.kd_wrist = 1.5

        self.all_motor_q = None
        self.arm_velocity_limit = 20.0
        self.control_dt = 1.0 / 250.0

        self._speed_gradual_max = False
        self._gradual_start_time = None
        self._gradual_time = None

        if self.motion_mode:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Motion, hg_LowCmd)
        else:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Debug, hg_LowCmd)
        self.lowcmd_publisher.Init()
        self.lowstate_buffer = DataBuffer()
        self.lowstate_subscriber = None

        if self.simulation_mode:
            self.lowstate_buffer.SetData(_zero_lowstate(G1_29_LowState))
            logger_mp.info("[G1_29_ArmController] Simulation mode: command-only DDS, skip lowstate wait.")
        else:
            self.lowstate_subscriber = ChannelSubscriber(kTopicLowState, hg_LowState)
            self.lowstate_subscriber.Init()
            self.subscribe_thread = threading.Thread(target=self._subscribe_motor_state)
            self.subscribe_thread.daemon = True
            self.subscribe_thread.start()

            deadline = time.monotonic() + self.state_timeout
            while not self._fresh_valid_state():
                if self._stop_event.is_set() or time.monotonic() >= deadline:
                    self.stop()
                    raise RuntimeError("G1_29 requires fresh valid rt/lowstate before publishing.")
                time.sleep(0.01)

        # initialize hg's lowcmd msg
        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.msg.mode_pr = 0
        self.msg.mode_machine = self.get_mode_machine()

        snapshot = self.lowstate_buffer.GetData()
        self.all_motor_q = np.array([snapshot.motor_state[id].q for id in G1_29_JointIndex])
        self.q_target = np.array([self.all_motor_q[id] for id in G1_29_JointArmIndex])
        logger_mp.debug(f"Current all body motor state q:\n{self.all_motor_q} \n")
        logger_mp.debug(f"Current two arms motor state q:\n{self.get_current_dual_arm_q()}\n")
        logger_mp.info("Lock all joints except two arms...")

        arm_indices = set(member.value for member in G1_29_JointArmIndex)
        for id in G1_29_JointIndex:
            self.msg.motor_cmd[id].mode = 1
            if id.value in arm_indices:
                if self._Is_wrist_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_wrist
                    self.msg.motor_cmd[id].kd = self.kd_wrist
                else:
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
            else:
                if self._Is_weak_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
                else:
                    self.msg.motor_cmd[id].kp = self.kp_high
                    self.msg.motor_cmd[id].kd = self.kd_high
            self.msg.motor_cmd[id].q  = self.all_motor_q[id]
        logger_mp.info("Lock OK!")

        # initialize publish thread
        self.publish_thread = threading.Thread(target=self._ctrl_motor_state)
        self.ctrl_lock = threading.Lock()
        self.publish_thread.daemon = True
        self.publish_thread.start()

        logger_mp.info("Initialize G1_29_ArmController OK!")

    def _subscribe_motor_state(self):
        while not self._stop_event.is_set():
            msg = self.lowstate_subscriber.Read()
            if msg is not None:
                if getattr(msg, "mode_machine", None) is None or len(getattr(msg, "motor_state", ())) != G1_29_Num_Motors:
                    logger_mp.error("[G1_29] Malformed lowstate, stopping controller.")
                    self._stop_event.set()
                    return
                lowstate = G1_29_LowState()
                lowstate.mode_machine = msg.mode_machine
                for id in range(G1_29_Num_Motors):
                    lowstate.motor_state[id].q  = msg.motor_state[id].q
                    lowstate.motor_state[id].dq = msg.motor_state[id].dq
                if not all(np.isfinite(m.q) and np.isfinite(m.dq) for m in lowstate.motor_state):
                    logger_mp.error("[G1_29] Non-finite lowstate, stopping controller.")
                    self._stop_event.set()
                    return
                self.lowstate_buffer.SetData(lowstate)
            self._stop_event.wait(0.002)

    def clip_arm_q_target(self, target_q, velocity_limit):
        current_q = self.get_current_dual_arm_q()
        delta = target_q - current_q
        motion_scale = np.max(np.abs(delta)) / (velocity_limit * self.control_dt)
        cliped_arm_q_target = current_q + delta / max(motion_scale, 1.0)
        return cliped_arm_q_target

    def _ctrl_motor_state(self):
        if self.motion_mode:
            self.msg.motor_cmd[G1_29_JointIndex.kNotUsedJoint0].q = 1.0;

        while not self._stop_event.is_set():
            start_time = time.time()

            if not self.simulation_mode and not self._fresh_valid_state():
                logger_mp.error("[G1_29] Lowstate stale or invalid, stopping publication.")
                self._stop_event.set()
                break

            with self.ctrl_lock:
                arm_q_target     = self.q_target
                arm_tauff_target = self.tauff_target

            if self.simulation_mode:
                cliped_arm_q_target = arm_q_target
            else:
                cliped_arm_q_target = self.clip_arm_q_target(arm_q_target, velocity_limit = self.arm_velocity_limit)

            for idx, id in enumerate(G1_29_JointArmIndex):
                self.msg.motor_cmd[id].q = cliped_arm_q_target[idx]
                self.msg.motor_cmd[id].dq = 0
                self.msg.motor_cmd[id].tau = arm_tauff_target[idx]   

            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)

            if self._speed_gradual_max is True:
                t_elapsed = start_time - self._gradual_start_time
                self.arm_velocity_limit = 20.0 + (10.0 * min(1.0, t_elapsed / 5.0))

            current_time = time.time()
            all_t_elapsed = current_time - start_time
            sleep_time = max(0, (self.control_dt - all_t_elapsed))
            self._stop_event.wait(sleep_time)
            # logger_mp.debug(f"arm_velocity_limit:{self.arm_velocity_limit}")
            # logger_mp.debug(f"sleep_time:{sleep_time}")

    def ctrl_dual_arm(self, q_target, tauff_target):
        '''Set control target values q & tau of the left and right arm motors.'''
        q_target = np.asarray(q_target, dtype=np.float64)
        tauff_target = np.asarray(tauff_target, dtype=np.float64)
        if any(v.shape != (14,) or not np.isfinite(v).all() for v in (q_target, tauff_target)):
            raise ValueError("G1_29 requires 14 finite joint positions and torques")
        with self.ctrl_lock:
            self.q_target = q_target.copy()
            self.tauff_target = tauff_target.copy()

    def get_mode_machine(self):
        '''Return current dds mode machine.'''
        return 0 if self.simulation_mode else self.lowstate_buffer.GetData().mode_machine
    
    def get_current_motor_q(self):
        '''Return current state q of all body motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in G1_29_JointIndex])
    
    def get_current_dual_arm_q(self):
        '''Return current state q of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in G1_29_JointArmIndex])
    
    def get_current_dual_arm_dq(self):
        '''Return current state dq of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].dq for id in G1_29_JointArmIndex])
    
    def ctrl_dual_arm_go_home(self):
        '''Move both the left and right arms of the robot to their home position by setting the target joint angles (q) and torques (tau) to zero.'''
        logger_mp.info("[G1_29_ArmController] ctrl_dual_arm_go_home start...")
        max_attempts = 100
        current_attempts = 0
        with self.ctrl_lock:
            self.q_target = np.zeros(14)
            # self.tauff_target = np.zeros(14)
        tolerance = 0.05  # Tolerance threshold for joint angles to determine "close to zero", can be adjusted based on your motor's precision requirements
        while current_attempts < max_attempts:
            current_q = self.get_current_dual_arm_q()
            if np.all(np.abs(current_q) < tolerance):
                if self.motion_mode:
                    for weight in np.linspace(1, 0, num=101):
                        self.msg.motor_cmd[G1_29_JointIndex.kNotUsedJoint0].q = weight;
                        time.sleep(0.02)
                logger_mp.info("[G1_29_ArmController] both arms have reached the home position.")
                break
            current_attempts += 1
            time.sleep(0.05)

    def speed_gradual_max(self, t = 5.0):
        '''Parameter t is the total time required for arms velocity to gradually increase to its maximum value, in seconds. The default is 5.0.'''
        self._gradual_start_time = time.time()
        self._gradual_time = t
        self._speed_gradual_max = True

    def speed_instant_max(self):
        '''set arms velocity to the maximum value immediately, instead of gradually increasing.'''
        self.arm_velocity_limit = 30.0

    def _Is_weak_motor(self, motor_index):
        weak_motors = [
            G1_29_JointIndex.kLeftAnklePitch.value,
            G1_29_JointIndex.kRightAnklePitch.value,
            # Left arm
            G1_29_JointIndex.kLeftShoulderPitch.value,
            G1_29_JointIndex.kLeftShoulderRoll.value,
            G1_29_JointIndex.kLeftShoulderYaw.value,
            G1_29_JointIndex.kLeftElbow.value,
            # Right arm
            G1_29_JointIndex.kRightShoulderPitch.value,
            G1_29_JointIndex.kRightShoulderRoll.value,
            G1_29_JointIndex.kRightShoulderYaw.value,
            G1_29_JointIndex.kRightElbow.value,
        ]
        return motor_index.value in weak_motors
    
    def _Is_wrist_motor(self, motor_index):
        wrist_motors = [
            G1_29_JointIndex.kLeftWristRoll.value,
            G1_29_JointIndex.kLeftWristPitch.value,
            G1_29_JointIndex.kLeftWristyaw.value,
            G1_29_JointIndex.kRightWristRoll.value,
            G1_29_JointIndex.kRightWristPitch.value,
            G1_29_JointIndex.kRightWristYaw.value,
        ]
        return motor_index.value in wrist_motors

class G1_29_JointArmIndex(IntEnum):
    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitch = 20
    kLeftWristyaw = 21

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitch = 27
    kRightWristYaw = 28

class G1_29_JointIndex(IntEnum):
    # Left leg
    kLeftHipPitch = 0
    kLeftHipRoll = 1
    kLeftHipYaw = 2
    kLeftKnee = 3
    kLeftAnklePitch = 4
    kLeftAnkleRoll = 5

    # Right leg
    kRightHipPitch = 6
    kRightHipRoll = 7
    kRightHipYaw = 8
    kRightKnee = 9
    kRightAnklePitch = 10
    kRightAnkleRoll = 11

    kWaistYaw = 12
    kWaistRoll = 13
    kWaistPitch = 14

    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitch = 20
    kLeftWristyaw = 21

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitch = 27
    kRightWristYaw = 28
    
    # not used
    kNotUsedJoint0 = 29
    kNotUsedJoint1 = 30
    kNotUsedJoint2 = 31
    kNotUsedJoint3 = 32
    kNotUsedJoint4 = 33
    kNotUsedJoint5 = 34

class G1_23_ArmController(_ArmControllerLifecycle):
    def __init__(self, motion_mode=False, simulation_mode=False, lowcmd_topic=None,
                 watchdog_timeout=None, *, defer_start=False):
        self._init_lifecycle()
        self.watchdog_timeout = watchdog_timeout
        self.last_target_at = None
        self.tracking_deadline = None
        self.watchdog_fault = False
        self.arm_sdk_weight = 1.0
        self.simulation_mode = simulation_mode
        self.motion_mode = motion_mode

        logger_mp.info("Initialize G1_23_ArmController...")
        self.q_target = None
        self.tauff_target = np.zeros(10)

        self.kp_high = 300.0
        self.kd_high = 3.0
        self.kp_low = 80.0
        self.kd_low = 3.0
        self.kp_wrist = 40.0
        self.kd_wrist = 1.5

        self.all_motor_q = None
        self.arm_velocity_limit = 20.0
        self.control_dt = 1.0 / 250.0

        self._speed_gradual_max = False
        self._gradual_start_time = None
        self._gradual_time = None

        self.lowcmd_publisher = self.lowstate_subscriber = None
        try:
            self._init_controller(lowcmd_topic, defer_start)
        except BaseException:
            self.stop()
            raise

    def _init_controller(self, lowcmd_topic, defer_start):
        if lowcmd_topic is not None:
            self.lowcmd_publisher = ChannelPublisher(lowcmd_topic, hg_LowCmd)
        elif self.motion_mode:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Motion, hg_LowCmd)
        else:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Debug, hg_LowCmd)
        self.lowcmd_publisher.Init()
        self.lowstate_subscriber = ChannelSubscriber(kTopicLowState, hg_LowState)
        self.lowstate_subscriber.Init()
        self.lowstate_buffer = DataBuffer()

        # initialize subscribe thread
        self.subscribe_thread = threading.Thread(target=self._subscribe_motor_state)
        self.subscribe_thread.daemon = True
        self.subscribe_thread.start()

        state_deadline = time.monotonic() + G1_23_STATE_TIMEOUT
        while True:
            lowstate, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
            if (
                lowstate is not None
                and 0.0 <= time.monotonic() - updated_at < G1_23_STATE_MAX_AGE
            ):
                break
            if time.monotonic() >= state_deadline:
                raise RuntimeError(
                    "G1_23 arm controller requires fresh valid lowstate before publishing."
                )
            logger_mp.warning("[G1_23_ArmController] Waiting for fresh valid lowstate...")
            time.sleep(0.05)
        logger_mp.info("[G1_23_ArmController] Subscribe dds ok.")

        self.ctrl_lock = threading.Lock()
        if not defer_start:
            self.start()

    def start(self, tracking_deadline=None):
        if self.publish_thread is not None or self._stop_event.is_set():
            raise RuntimeError("G1_23 arm controller cannot be started.")
        lowstate, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
        now = time.monotonic()
        max_age = min(G1_23_STATE_MAX_AGE, self.watchdog_timeout or G1_23_STATE_MAX_AGE)
        if lowstate is None or not 0.0 <= now - updated_at < max_age:
            raise RuntimeError("G1_23 arm startup requires fresh valid lowstate.")
        if tracking_deadline is not None and not now < tracking_deadline:
            raise RuntimeError("G1_23 arm startup requires fresh Quest tracking.")

        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.msg.mode_pr = 0
        self.msg.mode_machine = getattr(lowstate, "mode_machine", None)
        if self.msg.mode_machine is None:
            raise RuntimeError("G1_23 lowstate is missing mode_machine.")

        self.all_motor_q = np.array([lowstate.motor_state[joint].q for joint in G1_23_JointIndex])
        self.q_target = self.all_motor_q[list(G1_23_JointArmIndex)]
        if (
            self.all_motor_q.shape != (G1_23_Num_Motors,)
            or self.q_target.shape != (len(G1_23_JointArmIndex),)
            or not np.isfinite(self.all_motor_q).all()
            or not np.isfinite(self.q_target).all()
            or np.any(self.q_target < G1_23_ARM_POSITION_LIMITS[:, 0])
            or np.any(self.q_target > G1_23_ARM_POSITION_LIMITS[:, 1])
        ):
            raise RuntimeError("G1_23 lowstate contains invalid arm joint positions.")

        arm_indices = set(G1_23_JointArmIndex)
        for id in G1_23_JointIndex:
            if (id not in arm_indices
                    and (self.motion_mode or (not self.simulation_mode and id > G1_23_JointIndex.kWaistYaw))):
                continue
            self.msg.motor_cmd[id].mode = 1
            if id.value in arm_indices:
                if self._Is_wrist_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_wrist
                    self.msg.motor_cmd[id].kd = self.kd_wrist
                else:
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
            else:
                if self._Is_weak_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
                else:
                    self.msg.motor_cmd[id].kp = self.kp_high
                    self.msg.motor_cmd[id].kd = self.kd_high
            self.msg.motor_cmd[id].q  = self.all_motor_q[id]
        self.tracking_deadline = tracking_deadline
        self.last_target_at = now if tracking_deadline is not None else None
        self.publish_thread = threading.Thread(target=self._ctrl_motor_state)
        self.publish_thread.daemon = True
        self.publish_thread.start()

        logger_mp.info("Initialize G1_23_ArmController OK!")

    def _subscribe_motor_state(self):
        try:
            while not self._stop_event.is_set():
                msg = self.lowstate_subscriber.Read(timeout=0.1)
                if msg is not None and self._valid_g1_23_state(msg):
                    self.lowstate_buffer.SetData(msg)
        finally:
            self._stop_event.set()

    def stop(self, timeout=1.0):
        if not super().stop(timeout):
            return False
        stopped = True
        for name in ("lowcmd_publisher", "lowstate_subscriber"):
            endpoint = getattr(self, name, None)
            if endpoint is not None:
                setattr(self, name, None)
                try:
                    endpoint.Close()
                except Exception as exc:
                    logger_mp.error(f"[G1_23_ArmController] Failed to close {name}: {exc}")
                    stopped = False
        return stopped

    close = stop

    @staticmethod
    def _valid_g1_23_state(msg):
        try:
            if msg.mode_machine is None or len(msg.motor_state) != G1_23_Num_Motors:
                return False
            q = np.asarray([motor.q for motor in msg.motor_state], dtype=np.float64)
            dq = np.asarray([motor.dq for motor in msg.motor_state], dtype=np.float64)
            arm_q = q[[joint.value for joint in G1_23_JointArmIndex]]
            return (
                q.shape == (G1_23_Num_Motors,)
                and dq.shape == (G1_23_Num_Motors,)
                and np.isfinite(q).all()
                and np.isfinite(dq).all()
                and np.all(arm_q >= G1_23_ARM_POSITION_LIMITS[:, 0])
                and np.all(arm_q <= G1_23_ARM_POSITION_LIMITS[:, 1])
            )
        except (AttributeError, IndexError, TypeError, ValueError):
            return False

    def clip_arm_q_target(self, target_q, velocity_limit, current_q=None):
        if current_q is None:
            current_q = self.get_current_dual_arm_q()
        delta = target_q - current_q
        motion_scale = np.max(np.abs(delta)) / (velocity_limit * self.control_dt)
        cliped_arm_q_target = current_q + delta / max(motion_scale, 1.0)
        return cliped_arm_q_target

    def _ctrl_motor_state(self):
        try:
            self._publish_motor_commands()
        except Exception:
            logger_mp.exception("[G1_23_ArmController] Arm publisher failed.")
        finally:
            self._stop_event.set()

    def _publish_motor_commands(self):
        while not self._stop_event.is_set():
            start_time = time.monotonic()

            lowstate, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
            max_age = min(G1_23_STATE_MAX_AGE, self.watchdog_timeout or G1_23_STATE_MAX_AGE)
            if (
                lowstate is None
                or not 0.0 <= time.monotonic() - updated_at < max_age
                or lowstate.mode_machine != self.msg.mode_machine
            ):
                logger_mp.error("[G1_23_ArmController] Lowstate stale or mode changed; stopping arm publication.")
                return

            with self.ctrl_lock:
                tracking_deadline = self.tracking_deadline
                last_target_at = self.last_target_at
                arm_q_target = self.q_target
                arm_tauff_target = self.tauff_target
                if self.motion_mode:
                    self.msg.motor_cmd[G1_23_JointIndex.kNotUsedJoint0].q = self.arm_sdk_weight

            if self.simulation_mode:
                cliped_arm_q_target = arm_q_target
            else:
                current_q = np.array([lowstate.motor_state[joint].q for joint in G1_23_JointArmIndex])
                cliped_arm_q_target = self.clip_arm_q_target(arm_q_target, self.arm_velocity_limit, current_q)

            for idx, id in enumerate(G1_23_JointArmIndex):
                self.msg.motor_cmd[id].q = cliped_arm_q_target[idx]
                self.msg.motor_cmd[id].dq = 0
                self.msg.motor_cmd[id].tau = arm_tauff_target[idx]      

            self.msg.crc = self.crc.Crc(self.msg)
            now = time.monotonic()
            if ((tracking_deadline is not None and now >= tracking_deadline)
                    or (self.watchdog_timeout is not None and last_target_at is not None
                        and now - last_target_at >= self.watchdog_timeout)):
                self.watchdog_fault = True
                logger_mp.error("[G1_23_ArmController] Quest tracking or arm target expired.")
                return
            if self._stop_event.is_set() or now - updated_at >= max_age:
                return
            if self.lowcmd_publisher.Write(self.msg) is False:
                logger_mp.error("[G1_23_ArmController] DDS write failed; stopping arm publication.")
                return

            if self._speed_gradual_max is True:
                t_elapsed = start_time - self._gradual_start_time
                self.arm_velocity_limit = 20.0 + (10.0 * np.clip(t_elapsed / self._gradual_time, 0.0, 1.0))

            current_time = time.monotonic()
            all_t_elapsed = current_time - start_time
            sleep_time = max(0, (self.control_dt - all_t_elapsed))
            self._stop_event.wait(sleep_time)
            # logger_mp.debug(f"arm_velocity_limit:{self.arm_velocity_limit}")
            # logger_mp.debug(f"sleep_time:{sleep_time}")

    def ctrl_dual_arm(self, q_target, tauff_target, *, tracking_deadline=None):
        '''Set control target values q & tau of the left and right arm motors.'''
        q_target = np.array(q_target, dtype=np.float64, copy=True)
        tauff_target = np.array(tauff_target, dtype=np.float64, copy=True)
        if (
            q_target.shape != (10,) or tauff_target.shape != (10,)
            or not np.isfinite(q_target).all() or not np.isfinite(tauff_target).all()
            or np.any(q_target < G1_23_ARM_POSITION_LIMITS[:, 0])
            or np.any(q_target > G1_23_ARM_POSITION_LIMITS[:, 1])
        ):
            self.watchdog_fault = True
            self._stop_event.set()
            raise ValueError("Invalid G1_23 arm target or feedforward")
        with self.ctrl_lock:
            now = time.monotonic()
            if tracking_deadline is not None:
                if not now < tracking_deadline:
                    self.watchdog_fault = True
                    self._stop_event.set()
                    raise RuntimeError("Quest tracking expired before the arm target was ready.")
                self.tracking_deadline = tracking_deadline
            self.last_target_at = now
            self.q_target = q_target
            self.tauff_target = tauff_target

    def get_mode_machine(self):
        '''Return current dds mode machine.'''
        return self.lowstate_buffer.GetData().mode_machine
    
    def get_current_motor_q(self):
        '''Return current state q of all body motors.'''
        state = self.lowstate_buffer.GetData()
        return np.array([state.motor_state[id].q for id in G1_23_JointIndex])

    def get_current_dual_arm_state(self):
        state = self.lowstate_buffer.GetData()
        q, dq = np.array([(state.motor_state[joint].q, state.motor_state[joint].dq)
                         for joint in G1_23_JointArmIndex]).T
        return q, dq
    
    def get_current_dual_arm_q(self):
        '''Return current state q of the left and right arm motors.'''
        return self.get_current_dual_arm_state()[0]
    
    def get_current_dual_arm_dq(self):
        '''Return current state dq of the left and right arm motors.'''
        return self.get_current_dual_arm_state()[1]
    
    def ctrl_dual_arm_go_home(self):
        '''Move both the left and right arms of the robot to their home position by setting the target joint angles (q) and torques (tau) to zero.'''
        logger_mp.info("[G1_23_ArmController] ctrl_dual_arm_go_home start...")
        max_attempts = 100
        current_attempts = 0
        with self.ctrl_lock:
            self.tracking_deadline = None
            self.last_target_at = None
            self.q_target = np.zeros(10)
            self.tauff_target = np.zeros(10)
        tolerance = 0.05  # Tolerance threshold for joint angles to determine "close to zero", can be adjusted based on your motor's precision requirements
        while current_attempts < max_attempts and not self._stop_event.is_set():
            current_q = self.get_current_dual_arm_q()
            if np.all(np.abs(current_q) < tolerance):
                if self.motion_mode:
                    for weight in np.linspace(1, 0, num=101):
                        with self.ctrl_lock:
                            self.arm_sdk_weight = weight
                        if self._stop_event.wait(0.02):
                            return
                logger_mp.info("[G1_23_ArmController] both arms have reached the home position.")
                break
            current_attempts += 1
            self._stop_event.wait(0.05)

    def speed_gradual_max(self, t = 5.0):
        '''Parameter t is the total time required for arms velocity to gradually increase to its maximum value, in seconds. The default is 5.0.'''
        self._gradual_start_time = time.monotonic()
        self._gradual_time = t
        self._speed_gradual_max = True

    def speed_instant_max(self):
        '''set arms velocity to the maximum value immediately, instead of gradually increasing.'''
        self.arm_velocity_limit = 30.0

    def _Is_weak_motor(self, motor_index):
        weak_motors = [
            G1_23_JointIndex.kLeftAnklePitch.value,
            G1_23_JointIndex.kRightAnklePitch.value,
            # Left arm
            G1_23_JointIndex.kLeftShoulderPitch.value,
            G1_23_JointIndex.kLeftShoulderRoll.value,
            G1_23_JointIndex.kLeftShoulderYaw.value,
            G1_23_JointIndex.kLeftElbow.value,
            # Right arm
            G1_23_JointIndex.kRightShoulderPitch.value,
            G1_23_JointIndex.kRightShoulderRoll.value,
            G1_23_JointIndex.kRightShoulderYaw.value,
            G1_23_JointIndex.kRightElbow.value,
        ]
        return motor_index.value in weak_motors
    
    def _Is_wrist_motor(self, motor_index):
        wrist_motors = [
            G1_23_JointIndex.kLeftWristRoll.value,
            G1_23_JointIndex.kRightWristRoll.value,
        ]
        return motor_index.value in wrist_motors

class G1_23_JointArmIndex(IntEnum):
    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26

class G1_23_JointIndex(IntEnum):
    # Left leg
    kLeftHipPitch = 0
    kLeftHipRoll = 1
    kLeftHipYaw = 2
    kLeftKnee = 3
    kLeftAnklePitch = 4
    kLeftAnkleRoll = 5

    # Right leg
    kRightHipPitch = 6
    kRightHipRoll = 7
    kRightHipYaw = 8
    kRightKnee = 9
    kRightAnklePitch = 10
    kRightAnkleRoll = 11

    kWaistYaw = 12
    kWaistRollNotUsed = 13
    kWaistPitchNotUsed = 14

    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitchNotUsed = 20
    kLeftWristyawNotUsed = 21

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitchNotUsed = 27
    kRightWristYawNotUsed = 28
    
    # not used
    kNotUsedJoint0 = 29
    kNotUsedJoint1 = 30
    kNotUsedJoint2 = 31
    kNotUsedJoint3 = 32
    kNotUsedJoint4 = 33
    kNotUsedJoint5 = 34

class H1_2_ArmController(_ArmControllerLifecycle):
    expected_body_motors = 35
    ARM_POSITION_LIMITS = np.array([
        [-3.14, 1.57], [-0.38, 3.4], [-2.66, 3.01], [-0.95, 3.18],
        [-3.01, 2.75], [-0.47, 0.47], [-1.27, 1.27],
        [-3.14, 1.57], [-3.4, 0.38], [-3.01, 2.66], [-0.95, 3.18],
        [-2.75, 3.01], [-0.47, 0.47], [-1.27, 1.27],
    ], dtype=np.float64)
    ARM_VELOCITY_LIMITS = np.array([9, 9, 20, 20, 31.4, 31.4, 31.4] * 2, dtype=np.float64)
    def __init__(self, motion_mode = False, simulation_mode = False):
        self._init_lifecycle()
        self.simulation_mode = simulation_mode
        self.motion_mode = motion_mode
        
        logger_mp.info("Initialize H1_2_ArmController...")
        self.q_target = np.zeros(14)
        self.tauff_target = np.zeros(14)

        self.kp_high = 300.0
        self.kd_high = 5.0
        self.kp_low = 140.0
        self.kd_low = 3.0
        self.kp_wrist = 50.0
        self.kd_wrist = 2.0

        self.all_motor_q = None
        self.arm_velocity_limit = 20.0
        self.control_dt = 1.0 / 250.0

        self._speed_gradual_max = False
        self._gradual_start_time = None
        self._gradual_time = None


        if self.motion_mode:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Motion, hg_LowCmd)
        else:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Debug, hg_LowCmd)
        self.lowcmd_publisher.Init()
        self.lowstate_subscriber = ChannelSubscriber(kTopicLowState, hg_LowState)
        self.lowstate_subscriber.Init()
        self.lowstate_buffer = DataBuffer()

        # initialize subscribe thread
        self.subscribe_thread = threading.Thread(target=self._subscribe_motor_state)
        self.subscribe_thread.daemon = True
        self.subscribe_thread.start()

        state_deadline = time.monotonic() + 10.0
        while True:
            lowstate, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
            if lowstate is not None and 0.0 <= time.monotonic() - updated_at < 0.5:
                break
            if time.monotonic() >= state_deadline:
                self.stop()
                raise RuntimeError("H1_2_ArmController requires fresh lowstate before publishing.")
            time.sleep(0.05)
        logger_mp.info("[H1_2_ArmController] Subscribe dds ok.")

        # initialize hg's lowcmd msg
        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.msg.mode_pr = 0
        self.msg.mode_machine = getattr(lowstate, "mode_machine", None)
        if self.msg.mode_machine is None:
            self.stop()
            raise RuntimeError("H1_2 lowstate is missing mode_machine.")

        self.all_motor_q = np.array([motor.q for motor in lowstate.motor_state[:35]])
        self.q_target = np.array([self.all_motor_q[id] for id in H1_2_JointArmIndex])
        all_motor_dq = np.array([motor.dq for motor in lowstate.motor_state[:35]])
        if (self.all_motor_q.shape != (35,) or all_motor_dq.shape != (35,)
                or not np.isfinite(self.all_motor_q).all() or not np.isfinite(all_motor_dq).all()):
            self.stop()
            raise RuntimeError("H1_2_ArmController received invalid motor position or velocity state.")
        if (np.any(self.q_target < self.ARM_POSITION_LIMITS[:, 0])
                or np.any(self.q_target > self.ARM_POSITION_LIMITS[:, 1])):
            self.stop()
            raise RuntimeError("H1_2 measured arm state is outside validated joint limits.")
        logger_mp.info(f"Current all body motor state q:\n{self.all_motor_q} \n")
        logger_mp.info(f"Current two arms motor state q:\n{self.get_current_dual_arm_q()}\n")
        logger_mp.info("Lock all joints except two arms...")

        arm_indices = set(member.value for member in H1_2_JointArmIndex)
        for id in H1_2_JointIndex:
            self.msg.motor_cmd[id].mode = 1
            if id.value in arm_indices:
                if self._Is_wrist_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_wrist
                    self.msg.motor_cmd[id].kd = self.kd_wrist
                else:
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
            else:
                if self._Is_weak_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
                else:
                    self.msg.motor_cmd[id].kp = self.kp_high
                    self.msg.motor_cmd[id].kd = self.kd_high
            self.msg.motor_cmd[id].q  = self.all_motor_q[id]
        logger_mp.info("Lock OK!")

        # initialize publish thread
        self.publish_thread = threading.Thread(target=self._ctrl_motor_state)
        self.ctrl_lock = threading.Lock()
        self.publish_thread.daemon = True
        self.publish_thread.start()

        logger_mp.info("Initialize H1_2_ArmController OK!")

    def _subscribe_motor_state(self):
        while not self._stop_event.is_set():
            msg = self.lowstate_subscriber.Read()
            if msg is not None:
                lowstate = H1_2_LowState()
                lowstate.mode_machine = msg.mode_machine
                for id in range(H1_2_Num_Motors):
                    lowstate.motor_state[id].q  = msg.motor_state[id].q
                    lowstate.motor_state[id].dq = msg.motor_state[id].dq
                self.lowstate_buffer.SetData(lowstate)
            self._stop_event.wait(0.002)

    def clip_arm_q_target(self, target_q, velocity_limit):
        current_q = self.get_current_dual_arm_q()
        delta = target_q - current_q
        motion_scale = np.max(np.abs(delta)) / (velocity_limit * self.control_dt)
        cliped_arm_q_target = current_q + delta / max(motion_scale, 1.0)
        return cliped_arm_q_target

    def _ctrl_motor_state(self):
        if self.motion_mode:
            self.msg.motor_cmd[H1_2_JointIndex.kNotUsedJoint0].q = 1.0;

        while not self._stop_event.is_set():
            start_time = time.time()

            if not self._fresh_valid_state():
                logger_mp.error("[H1_2_ArmController] Lowstate stale or invalid; stopping command publication.")
                self._stop_event.set()
                break

            with self.ctrl_lock:
                arm_q_target     = self.q_target
                arm_tauff_target = self.tauff_target

            arm_q_target = np.asarray(arm_q_target, dtype=np.float64)
            if (arm_q_target.shape != (14,) or not np.isfinite(arm_q_target).all()
                    or np.any(arm_q_target < self.ARM_POSITION_LIMITS[:, 0])
                    or np.any(arm_q_target > self.ARM_POSITION_LIMITS[:, 1])):
                logger_mp.error("[H1_2_ArmController] Invalid or out-of-limit arm target; stopping command publication.")
                self._stop_event.set()
                break
            current_q = self.get_current_dual_arm_q()
            cliped_arm_q_target = _limit_velocity_step(
                current_q, arm_q_target, self.ARM_VELOCITY_LIMITS, self.control_dt
            )

            for idx, id in enumerate(H1_2_JointArmIndex):
                self.msg.motor_cmd[id].q = cliped_arm_q_target[idx]
                self.msg.motor_cmd[id].dq = 0
                self.msg.motor_cmd[id].tau = arm_tauff_target[idx]      

            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)

            if self._speed_gradual_max is True:
                t_elapsed = start_time - self._gradual_start_time
                self.arm_velocity_limit = 20.0 + (10.0 * min(1.0, t_elapsed / 5.0))

            current_time = time.time()
            all_t_elapsed = current_time - start_time
            sleep_time = max(0, (self.control_dt - all_t_elapsed))
            self._stop_event.wait(sleep_time)
            # logger_mp.debug(f"arm_velocity_limit:{self.arm_velocity_limit}")
            # logger_mp.debug(f"sleep_time:{sleep_time}")

    def ctrl_dual_arm(self, q_target, tauff_target):
        '''Set control target values q & tau of the left and right arm motors.'''
        q_target = np.asarray(q_target, dtype=np.float64)
        tauff_target = np.asarray(tauff_target, dtype=np.float64)
        if (q_target.shape != (14,) or tauff_target.shape != (14,)
                or not np.isfinite(q_target).all() or not np.isfinite(tauff_target).all()
                or np.any(q_target < self.ARM_POSITION_LIMITS[:, 0])
                or np.any(q_target > self.ARM_POSITION_LIMITS[:, 1])):
            raise ValueError("H1-2 IK target must be finite and within validated arm joint limits")
        with self.ctrl_lock:
            self.q_target = q_target.copy()
            self.tauff_target = tauff_target.copy()

    def get_mode_machine(self):
        '''Return current dds mode machine.'''
        return self.lowstate_subscriber.Read().mode_machine
    
    def get_current_motor_q(self):
        '''Return current state q of all body motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in H1_2_JointIndex])
    
    def get_current_dual_arm_q(self):
        '''Return current state q of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in H1_2_JointArmIndex])
    
    def get_current_dual_arm_dq(self):
        '''Return current state dq of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].dq for id in H1_2_JointArmIndex])
    
    def ctrl_dual_arm_go_home(self):
        '''Move both the left and right arms of the robot to their home position by setting the target joint angles (q) and torques (tau) to zero.'''
        logger_mp.info("[H1_2_ArmController] ctrl_dual_arm_go_home start...")
        max_attempts = 100
        current_attempts = 0
        with self.ctrl_lock:
            self.q_target = np.zeros(14)
            # self.tauff_target = np.zeros(14)
        tolerance = 0.05  # Tolerance threshold for joint angles to determine "close to zero", can be adjusted based on your motor's precision requirements
        while current_attempts < max_attempts:
            current_q = self.get_current_dual_arm_q()
            if np.all(np.abs(current_q) < tolerance):
                if self.motion_mode:
                    for weight in np.linspace(1, 0, num=101):
                        self.msg.motor_cmd[H1_2_JointIndex.kNotUsedJoint0].q = weight;
                        time.sleep(0.02)
                logger_mp.info("[H1_2_ArmController] both arms have reached the home position.")
                break
            current_attempts += 1
            time.sleep(0.05)

    def speed_gradual_max(self, t = 5.0):
        '''Parameter t is the total time required for arms velocity to gradually increase to its maximum value, in seconds. The default is 5.0.'''
        self._gradual_start_time = time.time()
        self._gradual_time = t
        self._speed_gradual_max = True

    def speed_instant_max(self):
        '''set arms velocity to the maximum value immediately, instead of gradually increasing.'''
        self.arm_velocity_limit = 30.0

    def _Is_weak_motor(self, motor_index):
        weak_motors = [
            H1_2_JointIndex.kLeftAnkle.value,
            H1_2_JointIndex.kRightAnkle.value,
            # Left arm
            H1_2_JointIndex.kLeftShoulderPitch.value,
            H1_2_JointIndex.kLeftShoulderRoll.value,
            H1_2_JointIndex.kLeftShoulderYaw.value,
            H1_2_JointIndex.kLeftElbowPitch.value,
            # Right arm
            H1_2_JointIndex.kRightShoulderPitch.value,
            H1_2_JointIndex.kRightShoulderRoll.value,
            H1_2_JointIndex.kRightShoulderYaw.value,
            H1_2_JointIndex.kRightElbowPitch.value,
        ]
        return motor_index.value in weak_motors
    
    def _Is_wrist_motor(self, motor_index):
        wrist_motors = [
            H1_2_JointIndex.kLeftElbowRoll.value,
            H1_2_JointIndex.kLeftWristPitch.value,
            H1_2_JointIndex.kLeftWristyaw.value,
            H1_2_JointIndex.kRightElbowRoll.value,
            H1_2_JointIndex.kRightWristPitch.value,
            H1_2_JointIndex.kRightWristYaw.value,
        ]
        return motor_index.value in wrist_motors
    
class H1_2_JointArmIndex(IntEnum):
    # Left arm
    kLeftShoulderPitch = 13
    kLeftShoulderRoll = 14
    kLeftShoulderYaw = 15
    kLeftElbowPitch = 16
    kLeftElbowRoll = 17
    kLeftWristPitch = 18
    kLeftWristyaw = 19

    # Right arm
    kRightShoulderPitch = 20
    kRightShoulderRoll = 21
    kRightShoulderYaw = 22
    kRightElbowPitch = 23
    kRightElbowRoll = 24
    kRightWristPitch = 25
    kRightWristYaw = 26

class H1_2_JointIndex(IntEnum):
    # Left leg
    kLeftHipYaw = 0
    kLeftHipRoll = 1
    kLeftHipPitch = 2
    kLeftKnee = 3
    kLeftAnkle = 4
    kLeftAnkleRoll = 5

    # Right leg
    kRightHipYaw = 6
    kRightHipRoll = 7
    kRightHipPitch = 8
    kRightKnee = 9
    kRightAnkle = 10
    kRightAnkleRoll = 11

    kWaistYaw = 12

    # Left arm
    kLeftShoulderPitch = 13
    kLeftShoulderRoll = 14
    kLeftShoulderYaw = 15
    kLeftElbowPitch = 16
    kLeftElbowRoll = 17
    kLeftWristPitch = 18
    kLeftWristyaw = 19

    # Right arm
    kRightShoulderPitch = 20
    kRightShoulderRoll = 21
    kRightShoulderYaw = 22
    kRightElbowPitch = 23
    kRightElbowRoll = 24
    kRightWristPitch = 25
    kRightWristYaw = 26

    kNotUsedJoint0 = 27
    kNotUsedJoint1 = 28
    kNotUsedJoint2 = 29
    kNotUsedJoint3 = 30
    kNotUsedJoint4 = 31
    kNotUsedJoint5 = 32
    kNotUsedJoint6 = 33
    kNotUsedJoint7 = 34

class H1_ArmController(_ArmControllerLifecycle):
    expected_body_motors = H1_Num_Motors
    ARM_POSITION_LIMITS = np.array(H1_ARM_POSITION_LIMITS, dtype=np.float64)
    ARM_VELOCITY_LIMITS = np.array([9, 9, 20, 20] * 2, dtype=np.float64)
    # Unitree SDK2 Python's H1 InitLowCmd uses these with zero gains and torque.
    POS_STOP_F = 2.146e9
    VEL_STOP_F = 16000.0

    def __init__(self, simulation_mode=False, *, seated=False):
        self._init_lifecycle()
        self.simulation_mode = simulation_mode
        self.seated = seated
        self._tracking_deadline = 0.0
        self._feedback_error = None
        
        logger_mp.info("Initialize H1_ArmController...")
        self.q_target = np.zeros(8)
        self.tauff_target = np.zeros(8)

        self.kp_high = 300.0
        self.kd_high = 5.0
        self.kp_low = 140.0
        self.kd_low = 3.0

        self.all_motor_q = None
        self.arm_velocity_limit = 20.0
        self.control_dt = 1.0 / 250.0

        self._speed_gradual_max = False
        self._gradual_start_time = None
        self._gradual_time = None

        self.lowcmd_publisher = self.lowstate_subscriber = None
        try:
            self._init_controller()
        except BaseException:
            self.stop()
            raise

    def _init_controller(self):
        self.lowstate_buffer = DataBuffer()
        self.lowstate_subscriber = ChannelSubscriber(kTopicLowState, go_LowState)
        self.lowstate_subscriber.Init()

        # initialize subscribe thread
        self.subscribe_thread = threading.Thread(target=self._subscribe_motor_state)
        self.subscribe_thread.daemon = True
        self.subscribe_thread.start()

        state_deadline = time.monotonic() + 10.0
        while True:
            if self._feedback_error is not None:
                raise RuntimeError(str(self._feedback_error))
            lowstate, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
            if lowstate is not None and 0.0 <= time.monotonic() - updated_at < 0.5:
                break
            if self._stop_event.is_set() or time.monotonic() >= state_deadline:
                raise RuntimeError("H1_ArmController requires fresh lowstate before publishing.")
            self._stop_event.wait(0.05)
        logger_mp.info("[H1_ArmController] Subscribe dds ok.")

        # initialize h1's lowcmd msg
        self.crc = CRC()
        self.msg = unitree_go_msg_dds__LowCmd_()
        self.msg.head[0] = 0xFE
        self.msg.head[1] = 0xEF
        self.msg.level_flag = 0xFF
        self.msg.gpio = 0

        try:
            self.all_motor_q = self._validated_motor_q(lowstate)
        except (AttributeError, TypeError, ValueError) as exc:
            raise RuntimeError(str(exc)) from exc
        self.q_target = self.all_motor_q[list(H1_JointArmIndex)]

        arm_indices = set(H1_JointArmIndex)
        for id in H1_JointIndex:
            cmd = self.msg.motor_cmd[id]
            weak = self._Is_weak_motor(id)
            cmd.mode = 0x01 if weak else 0x0A
            if self.seated and id not in arm_indices:
                cmd.q, cmd.dq = self.POS_STOP_F, self.VEL_STOP_F
                cmd.kp = cmd.kd = cmd.tau = 0.0
            else:
                cmd.kp = self.kp_low if weak else self.kp_high
                cmd.kd = self.kd_low if weak else self.kd_high
                cmd.q = self.all_motor_q[id]

        self.ctrl_lock = threading.Lock()
        if not self.seated:
            self._init_lowcmd_publisher()
            self._start_publishing()
        logger_mp.info("Initialize H1_ArmController OK!")

    def stop(self, timeout=1.0):
        stopped = super().stop(timeout)
        if stopped:
            for name in ("lowcmd_publisher", "lowstate_subscriber"):
                endpoint = getattr(self, name, None)
                if endpoint is not None:
                    setattr(self, name, None)
                    try:
                        endpoint.Close()
                    except Exception as exc:
                        logger_mp.error(f"[H1_ArmController] Failed to close {name}: {exc}")
                        stopped = False
        return stopped

    close = stop

    @staticmethod
    def _validated_motor_q(state):
        values = np.asarray([(motor.q, motor.dq) for motor in state.motor_state], dtype=np.float64)
        if values.shape != (H1_Num_Motors, 2) or not np.isfinite(values).all():
            raise ValueError("H1 received invalid motor position or velocity state.")
        q = values[:, 0]
        error = h1_measured_arm_limit_error(q[list(H1_JointArmIndex)])
        if error:
            raise ValueError(error)
        return q

    def _init_lowcmd_publisher(self):
        self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Debug, go_LowCmd)
        self.lowcmd_publisher.Init()

    def _start_publishing(self):
        self.publish_thread = threading.Thread(target=self._ctrl_motor_state)
        self.publish_thread.daemon = True
        self.publish_thread.start()

    def activate_seated(self, tracking_deadline):
        if not self.seated or self.publish_thread is not None or self._stop_event.is_set():
            raise RuntimeError("H1 seated controller cannot be activated.")
        if not np.isfinite(tracking_deadline) or tracking_deadline <= time.monotonic():
            raise RuntimeError("H1 seated activation requires fresh Quest tracking.")
        try:
            self._init_lowcmd_publisher()
            state, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
            now = time.monotonic()
            if state is None or not 0.0 <= now - updated_at < 0.5:
                raise RuntimeError("H1 seated activation requires fresh lowstate.")
            if not now < tracking_deadline or self._stop_event.is_set():
                raise RuntimeError("H1 seated activation requires fresh Quest tracking and a running subscriber.")
            self.q_target = self._validated_motor_q(state)[list(H1_JointArmIndex)]
            self._tracking_deadline = tracking_deadline
            self._start_publishing()
        except BaseException:
            self.stop()
            raise

    def _subscribe_motor_state(self):
        try:
            while not self._stop_event.is_set():
                msg = self.lowstate_subscriber.Read(timeout=0.1)
                if msg is not None:
                    self._validated_motor_q(msg)
                    self.lowstate_buffer.SetData(msg)
        except Exception as exc:
            self._feedback_error = str(exc)
            logger_mp.error(f"[H1_ArmController] {exc} Stopping controller.")
            self._stop_event.set()

    def clip_arm_q_target(self, target_q, velocity_limit):
        current_q = self.get_current_dual_arm_q()
        delta = target_q - current_q
        motion_scale = np.max(np.abs(delta)) / (velocity_limit * self.control_dt)
        cliped_arm_q_target = current_q + delta / max(motion_scale, 1.0)
        return cliped_arm_q_target

    def _ctrl_motor_state(self):
        try:
            self._publish_motor_commands()
        except Exception as exc:
            logger_mp.error(f"[H1_ArmController] {exc}; stopping command publication.")
        finally:
            self._stop_event.set()

    def _publish_motor_commands(self):
        while not self._stop_event.is_set():
            start_time = time.time()

            state, updated_at = self.lowstate_buffer.GetDataWithTimestamp()
            if state is None or not 0.0 <= time.monotonic() - updated_at < 0.5:
                raise RuntimeError("Lowstate stale")
            current_q = self._validated_motor_q(state)[list(H1_JointArmIndex)]

            with self.ctrl_lock:
                arm_q_target     = self.q_target
                arm_tauff_target = self.tauff_target
                tracking_deadline = self._tracking_deadline

            arm_q_target = np.asarray(arm_q_target, dtype=np.float64)
            if (arm_q_target.shape != (8,) or not np.isfinite(arm_q_target).all()
                    or np.any(arm_q_target < self.ARM_POSITION_LIMITS[:, 0])
                    or np.any(arm_q_target > self.ARM_POSITION_LIMITS[:, 1])):
                raise ValueError("Invalid or out-of-limit arm target")
            arm_q_command = _limit_velocity_step(
                current_q, arm_q_target, self.ARM_VELOCITY_LIMITS, self.control_dt
            )
            arm_q_command = np.clip(arm_q_command, *self.ARM_POSITION_LIMITS.T)

            for idx, id in enumerate(H1_JointArmIndex):
                self.msg.motor_cmd[id].q = arm_q_command[idx]
                self.msg.motor_cmd[id].dq = 0
                self.msg.motor_cmd[id].tau = arm_tauff_target[idx]

            self.msg.crc = self.crc.Crc(self.msg)
            if self._stop_event.is_set():
                break
            now = time.monotonic()
            if now - updated_at >= 0.5 or (self.seated and not now < tracking_deadline):
                raise RuntimeError("Lowstate or Quest tracking expired")
            if self.lowcmd_publisher.Write(self.msg) is False:
                raise RuntimeError("DDS write failed")

            if self._speed_gradual_max is True:
                t_elapsed = start_time - self._gradual_start_time
                self.arm_velocity_limit = 20.0 + (10.0 * min(1.0, t_elapsed / 5.0))

            current_time = time.time()
            all_t_elapsed = current_time - start_time
            sleep_time = max(0, (self.control_dt - all_t_elapsed))
            self._stop_event.wait(sleep_time)

    def ctrl_dual_arm(self, q_target, tauff_target, *, tracking_deadline=None):
        '''Set control target values q & tau of the left and right arm motors.'''
        q_target = np.asarray(q_target, dtype=np.float64)
        tauff_target = np.asarray(tauff_target, dtype=np.float64)
        if (q_target.shape != (8,) or tauff_target.shape != (8,)
                or not np.isfinite(q_target).all() or not np.isfinite(tauff_target).all()
                or np.any(q_target < self.ARM_POSITION_LIMITS[:, 0])
                or np.any(q_target > self.ARM_POSITION_LIMITS[:, 1])):
            raise ValueError("H1 IK target must be finite and within validated arm joint limits")
        with self.ctrl_lock:
            if tracking_deadline is not None:
                now = time.monotonic()
                if (self._stop_event.is_set() or not now < self._tracking_deadline
                        or not np.isfinite(tracking_deadline) or not now < tracking_deadline):
                    self._stop_event.set()
                    raise RuntimeError("H1 seated Quest tracking expired; restart the session to activate again.")
                self._tracking_deadline = tracking_deadline
            self.q_target = q_target.copy()
            self.tauff_target = tauff_target.copy()
    
    def get_current_motor_q(self):
        '''Return current state q of all body motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in H1_JointIndex])
    
    def get_current_dual_arm_q(self):
        '''Return current state q of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in H1_JointArmIndex])
    
    def get_current_dual_arm_dq(self):
        '''Return current state dq of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].dq for id in H1_JointArmIndex])
    
    def ctrl_dual_arm_go_home(self):
        '''Move both the left and right arms of the robot to their home position by setting the target joint angles (q) and torques (tau) to zero.'''
        logger_mp.info("[H1_ArmController] ctrl_dual_arm_go_home start...")
        max_attempts = 100
        current_attempts = 0
        with self.ctrl_lock:
            self.q_target = np.zeros(8)
            # self.tauff_target = np.zeros(8)
        tolerance = 0.05  # Tolerance threshold for joint angles to determine "close to zero", can be adjusted based on your motor's precision requirements
        while current_attempts < max_attempts:
            current_q = self.get_current_dual_arm_q()
            if np.all(np.abs(current_q) < tolerance):
                logger_mp.info("[H1_ArmController] both arms have reached the home position.")
                break
            current_attempts += 1
            time.sleep(0.05)

    def speed_gradual_max(self, t = 5.0):
        '''Parameter t is the total time required for arms velocity to gradually increase to its maximum value, in seconds. The default is 5.0.'''
        self._gradual_start_time = time.time()
        self._gradual_time = t
        self._speed_gradual_max = True

    def speed_instant_max(self):
        '''set arms velocity to the maximum value immediately, instead of gradually increasing.'''
        self.arm_velocity_limit = 30.0

    def _Is_weak_motor(self, motor_index):
        weak_motors = [
            H1_JointIndex.kLeftAnkle.value,
            H1_JointIndex.kRightAnkle.value,
            # Left arm
            H1_JointIndex.kLeftShoulderPitch.value,
            H1_JointIndex.kLeftShoulderRoll.value,
            H1_JointIndex.kLeftShoulderYaw.value,
            H1_JointIndex.kLeftElbow.value,
            # Right arm
            H1_JointIndex.kRightShoulderPitch.value,
            H1_JointIndex.kRightShoulderRoll.value,
            H1_JointIndex.kRightShoulderYaw.value,
            H1_JointIndex.kRightElbow.value,
        ]
        return motor_index.value in weak_motors
    
class H1_JointIndex(IntEnum):
    kRightHipRoll = 0
    kRightHipPitch = 1
    kRightKnee = 2
    kLeftHipRoll = 3
    kLeftHipPitch = 4
    kLeftKnee = 5
    kWaistYaw = 6
    kLeftHipYaw = 7
    kRightHipYaw = 8
    kNotUsedJoint = 9
    kLeftAnkle = 10
    kRightAnkle = 11
    # Right arm
    kRightShoulderPitch = 12
    kRightShoulderRoll = 13
    kRightShoulderYaw = 14
    kRightElbow = 15
    # Left arm
    kLeftShoulderPitch = 16
    kLeftShoulderRoll = 17
    kLeftShoulderYaw = 18
    kLeftElbow = 19

class H2_ArmController(_ArmControllerLifecycle):
    def __init__(self, motion_mode=False, simulation_mode=False):
        self._init_lifecycle()
        logger_mp.info("Initialize H2_ArmController...")
        self.q_target = np.zeros(14)
        self.tauff_target = np.zeros(14)
        self.motion_mode = motion_mode
        self.simulation_mode = simulation_mode
        self.kp_high = 300.0
        self.kd_high = 5.0
        self.kp_low = 140.0
        self.kd_low = 3.0
        self.kp_wrist = 50.0
        self.kd_wrist = 2.0

        self.all_motor_q = None
        self.arm_velocity_limit = 20.0
        self.control_dt = 1.0 / 250.0

        self._speed_gradual_max = False
        self._gradual_start_time = None
        self._gradual_time = None
        
        if self.motion_mode:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Motion, hg_LowCmd)
        else:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Debug, hg_LowCmd)
        self.lowcmd_publisher.Init()
        self.lowstate_subscriber = ChannelSubscriber(kTopicLowState, hg_LowState)
        self.lowstate_subscriber.Init()
        self.lowstate_buffer = DataBuffer()

        # initialize subscribe thread
        self.subscribe_thread = threading.Thread(target=self._subscribe_motor_state)
        self.subscribe_thread.daemon = True
        self.subscribe_thread.start()

        while not self.lowstate_buffer.GetData():
            time.sleep(0.1)
            logger_mp.warning("[H2_ArmController] Waiting to subscribe dds...")
        logger_mp.info("[H2_ArmController] Subscribe dds ok.")

        # initialize hg's lowcmd msg
        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.msg.mode_pr = 0
        self.msg.mode_machine = self.get_mode_machine()

        self.all_motor_q = self.get_current_motor_q()
        logger_mp.debug(f"Current all body motor state q:\n{self.all_motor_q} \n")
        logger_mp.debug(f"Current two arms motor state q:\n{self.get_current_dual_arm_q()}\n")
        logger_mp.info("Lock all joints except two arms...")

        arm_indices = set(member.value for member in H2_JointArmIndex)
        for id in H2_JointIndex:
            self.msg.motor_cmd[id].mode = 1
            if id.value in arm_indices:
                if self._Is_wrist_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_wrist
                    self.msg.motor_cmd[id].kd = self.kd_wrist
                else:
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
            else:
                if self._Is_weak_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
                else:
                    self.msg.motor_cmd[id].kp = self.kp_high
                    self.msg.motor_cmd[id].kd = self.kd_high
            logger_mp.info(
                f"Motor {id.value} ({id.name}): kp={self.msg.motor_cmd[id].kp}, kd={self.msg.motor_cmd[id].kd}"
            )
            self.msg.motor_cmd[id].q = self.all_motor_q[id]
        logger_mp.info("Lock OK!")

        # initialize publish thread
        self.publish_thread = threading.Thread(target=self._ctrl_motor_state)
        self.ctrl_lock = threading.Lock()
        self.publish_thread.daemon = True
        self.publish_thread.start()

        logger_mp.info("Initialize H2_ArmController OK!")

    def _subscribe_motor_state(self):
        while not self._stop_event.is_set():
            msg = self.lowstate_subscriber.Read()
            if msg is not None:
                lowstate = H2_LowState()
                for id in range(35):
                    lowstate.motor_state[id].q = msg.motor_state[id].q
                    lowstate.motor_state[id].dq = msg.motor_state[id].dq
                self.lowstate_buffer.SetData(lowstate)
            self._stop_event.wait(0.002)

    def clip_arm_q_target(self, target_q, velocity_limit):
        current_q = self.get_current_dual_arm_q()
        delta = target_q - current_q
        motion_scale = np.max(np.abs(delta)) / (velocity_limit * self.control_dt)
        cliped_arm_q_target = current_q + delta / max(motion_scale, 1.0)
        return cliped_arm_q_target

    def _ctrl_motor_state(self):
        if self.motion_mode:
            self.msg.motor_cmd[H2_JointIndex.kNotUsedJoint0].q = 1.0

        while not self._stop_event.is_set():
            start_time = time.time()

            with self.ctrl_lock:
                arm_q_target = self.q_target
                arm_tauff_target = self.tauff_target

            if self.simulation_mode:
                cliped_arm_q_target = arm_q_target
            else:
                cliped_arm_q_target = self.clip_arm_q_target(arm_q_target, velocity_limit=self.arm_velocity_limit)

            for idx, id in enumerate(H2_JointArmIndex):
                self.msg.motor_cmd[id].q = cliped_arm_q_target[idx]
                self.msg.motor_cmd[id].dq = 0
                self.msg.motor_cmd[id].tau = arm_tauff_target[idx]

            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)

            if self._speed_gradual_max is True:
                t_elapsed = start_time - self._gradual_start_time
                self.arm_velocity_limit = 20.0 + (10.0 * min(1.0, t_elapsed / 5.0))

            current_time = time.time()
            all_t_elapsed = current_time - start_time
            sleep_time = max(0, (self.control_dt - all_t_elapsed))
            self._stop_event.wait(sleep_time)

    def ctrl_dual_arm(self, q_target, tauff_target):
        """Set control target values q & tau of the left and right arm motors."""
        with self.ctrl_lock:
            self.q_target = q_target
            self.tauff_target = tauff_target

    def get_mode_machine(self):
        """Return current dds mode machine."""
        return self.lowstate_subscriber.Read().mode_machine

    def get_current_motor_q(self):
        """Return current state q of all body motors."""
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in H2_JointIndex])

    def get_current_dual_arm_q(self):
        """Return current state q of the left and right arm motors."""
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in H2_JointArmIndex])

    def get_current_dual_arm_dq(self):
        """Return current state dq of the left and right arm motors."""
        return np.array([self.lowstate_buffer.GetData().motor_state[id].dq for id in H2_JointArmIndex])

    def ctrl_dual_arm_go_home(self):
        """Move both the left and right arms of the robot to their home position by setting the target joint angles (q) and torques (tau) to zero."""
        logger_mp.info("[H2_ArmController] ctrl_dual_arm_go_home start...")
        max_attempts = 100
        current_attempts = 0
        with self.ctrl_lock:
            self.q_target = np.zeros(14)
        tolerance = 0.05
        while current_attempts < max_attempts:
            current_q = self.get_current_dual_arm_q()
            if np.all(np.abs(current_q) < tolerance):
                if self.motion_mode:
                    for weight in np.linspace(1, 0, num=101):
                        self.msg.motor_cmd[H2_JointIndex.kNotUsedJoint0].q = weight
                        time.sleep(0.02)
                logger_mp.info("[H2_ArmController] both arms have reached the home position.")
                break
            current_attempts += 1
            time.sleep(0.05)

    def speed_gradual_max(self, t=5.0):
        self._gradual_start_time = time.time()
        self._gradual_time = t
        self._speed_gradual_max = True

    def speed_instant_max(self):
        self.arm_velocity_limit = 30.0

    def _Is_weak_motor(self, motor_index):
        weak_motors = [
            H2_JointIndex.kLeftAnklePitch.value,
            H2_JointIndex.kRightAnklePitch.value,
            # Left arm
            H2_JointIndex.kLeftShoulderPitch.value,
            H2_JointIndex.kLeftShoulderRoll.value,
            H2_JointIndex.kLeftShoulderYaw.value,
            H2_JointIndex.kLeftElbow.value,
            # Right arm
            H2_JointIndex.kRightShoulderPitch.value,
            H2_JointIndex.kRightShoulderRoll.value,
            H2_JointIndex.kRightShoulderYaw.value,
            H2_JointIndex.kRightElbow.value,
        ]
        return motor_index.value in weak_motors

    def _Is_wrist_motor(self, motor_index):
        wrist_motors = [
            H2_JointIndex.kLeftWristRoll.value,
            H2_JointIndex.kLeftWristPitch.value,
            H2_JointIndex.kLeftWristyaw.value,
            H2_JointIndex.kRightWristRoll.value,
            H2_JointIndex.kRightWristPitch.value,
            H2_JointIndex.kRightWristYaw.value,
        ]
        return motor_index.value in wrist_motors

class H2_JointArmIndex(IntEnum):
    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitch = 20
    kLeftWristyaw = 21

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitch = 27
    kRightWristYaw = 28


class H2_JointIndex(IntEnum):
    # Left leg
    kLeftHipPitch = 0
    kLeftHipRoll = 1
    kLeftHipYaw = 2
    kLeftKnee = 3
    kLeftAnklePitch = 4
    kLeftAnkleRoll = 5

    # Right leg
    kRightHipPitch = 6
    kRightHipRoll = 7
    kRightHipYaw = 8
    kRightKnee = 9
    kRightAnklePitch = 10
    kRightAnkleRoll = 11

    kWaistYaw = 12
    kWaistRoll = 13
    kWaistPitch = 14

    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitch = 20
    kLeftWristyaw = 21

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitch = 27
    kRightWristYaw = 28

    # Head
    kHeadPitch = 29
    kHeadYaw = 30

    # not used
    kNotUsedJoint0 = 31
    kNotUsedJoint1 = 32
    kNotUsedJoint2 = 33
    kNotUsedJoint3 = 34

if __name__ == "__main__":
    from robot_arm_ik import G1_29_ArmIK, G1_23_ArmIK, H1_2_ArmIK, H1_ArmIK, H2_ArmIK
    import pinocchio as pin

    ChannelFactoryInitialize(1) # 0 for real robot, 1 for simulation

    # arm_ik = G1_29_ArmIK(Unit_Test = True, Visualization = False)
    # arm = G1_29_ArmController(simulation_mode=True)
    # arm_ik = G1_23_ArmIK(Unit_Test = True, Visualization = False)
    # arm = G1_23_ArmController()
    # arm_ik = H1_2_ArmIK(Unit_Test = True, Visualization = False)
    # arm = H1_2_ArmController()
    # arm_ik = H1_ArmIK(Unit_Test = True, Visualization = True)
    # arm = H1_ArmController()
    arm_ik = H2_ArmIK(Unit_Test = True, Visualization = False)
    arm = H2_ArmController()


    # initial positon
    L_tf_target = pin.SE3(
        pin.Quaternion(1, 0, 0, 0),
        np.array([0.25, +0.25, 0.1]),
    )

    R_tf_target = pin.SE3(
        pin.Quaternion(1, 0, 0, 0),
        np.array([0.25, -0.25, 0.1]),
    )

    rotation_speed = 0.005  # Rotation speed in radians per iteration

    user_input = input("Please enter the start signal (enter 's' to start the subsequent program): \n")
    if user_input.lower() == 's':
        step = 0
        arm.speed_gradual_max()
        while True:
            if step <= 120:
                angle = rotation_speed * step
                L_quat = pin.Quaternion(np.cos(angle / 2), 0, np.sin(angle / 2), 0)  # y axis
                R_quat = pin.Quaternion(np.cos(angle / 2), 0, 0, np.sin(angle / 2))  # z axis

                L_tf_target.translation += np.array([0.001,  0.001, 0.001])
                R_tf_target.translation += np.array([0.001, -0.001, 0.001])
            else:
                angle = rotation_speed * (240 - step)
                L_quat = pin.Quaternion(np.cos(angle / 2), 0, np.sin(angle / 2), 0)  # y axis
                R_quat = pin.Quaternion(np.cos(angle / 2), 0, 0, np.sin(angle / 2))  # z axis

                L_tf_target.translation -= np.array([0.001,  0.001, 0.001])
                R_tf_target.translation -= np.array([0.001, -0.001, 0.001])

            L_tf_target.rotation = L_quat.toRotationMatrix()
            R_tf_target.rotation = R_quat.toRotationMatrix()

            current_lr_arm_q  = arm.get_current_dual_arm_q()
            current_lr_arm_dq = arm.get_current_dual_arm_dq()

            sol_q, sol_tauff = arm_ik.solve_ik(L_tf_target.homogeneous, R_tf_target.homogeneous, current_lr_arm_q, current_lr_arm_dq)

            arm.ctrl_dual_arm(sol_q, sol_tauff)

            step += 1
            if step > 240:
                step = 0
            time.sleep(0.01)
