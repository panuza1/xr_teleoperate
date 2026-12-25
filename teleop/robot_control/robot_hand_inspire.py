from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize # dds
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_                           # idl
from unitree_sdk2py.idl.default import unitree_go_msg_dds__MotorCmd_
import numpy as np
from enum import IntEnum
import threading
import time
from multiprocessing import Process, Array, Event

import logging_mp
logger_mp = logging_mp.getLogger(__name__)

Inspire_Num_Motors = 6
kTopicInspireDFXCommand = "rt/inspire/cmd"
kTopicInspireDFXState = "rt/inspire/state"

class Inspire_Controller_DFX:
    def __init__(self, left_hand_array, right_hand_array, dual_hand_data_lock = None, dual_hand_state_array = None,
                       dual_hand_action_array = None, fps = 100.0, Unit_Test = False, simulation_mode = False, xr_motion_data_ready_in = None,
                       glove_input = False, glove_hand_in = None, glove_updated_at_in = None,
                       glove_authorized_in = None, glove_finger_valid_in = None,
                       disable_right_ring = False, arm_stop_event = None):
        logger_mp.info("Initialize Inspire_Controller_DFX...")
        self.fps = fps
        self.Unit_Test = Unit_Test
        self.simulation_mode = simulation_mode
        self.glove_input = glove_input
        self.arm_stop_event = arm_stop_event
        self._state_ready = threading.Event()
        self._state_updated_at = 0.0
        self._state_lost = None
        self._state_lock = threading.Lock()
        self._stop_event = Event()
        self.hand_control_worker = None
        self.hand_retargeting = None
        if not self.glove_input:
            from teleop.robot_control.hand_retargeting import HandRetargeting, HandType
            self.hand_retargeting = HandRetargeting(
                HandType.INSPIRE_HAND_Unit_Test if self.Unit_Test else HandType.INSPIRE_HAND
            )

        # Shared Arrays for hand states (read by control_process)
        self.left_hand_state_array  = Array('d', Inspire_Num_Motors, lock=True)
        self.right_hand_state_array = Array('d', Inspire_Num_Motors, lock=True)

        self.HandCmb_publisher = self.HandState_subscriber = None
        try:
            # initialize handcmd publisher and handstate subscriber
            self.HandCmb_publisher = ChannelPublisher(kTopicInspireDFXCommand, MotorCmds_)
            self.HandCmb_publisher.Init()

            self.HandState_subscriber = ChannelSubscriber(kTopicInspireDFXState, MotorStates_)
            self.HandState_subscriber.Init(self._on_hand_state, 10)

            self._wait_for_hand_state()

            # Keep the DDS writer and its write loop in the process that created it.
            worker = threading.Thread
            self.hand_control_worker = worker(target=self.control_process, args=(left_hand_array, right_hand_array,  self.left_hand_state_array, self.right_hand_state_array,
                                                                              dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, xr_motion_data_ready_in, self._stop_event,
                                                                              glove_input, glove_hand_in, glove_updated_at_in, glove_authorized_in,
                                                                              glove_finger_valid_in, disable_right_ring))
            self.hand_control_worker.daemon = True
            self.hand_control_worker.start()

            logger_mp.info("Initialize Inspire_Controller_DFX OK!")

        except BaseException:
            self.stop()
            raise

    def _on_hand_state(self, hand_msg):
        if len(hand_msg.states) != 12:
            logger_mp.error("[Inspire_Controller_DFX] Invalid state motor count; ignoring sample.")
            return
        values = np.asarray([motor.q for motor in hand_msg.states], dtype=np.float64)
        lost = [int(motor.lost) for motor in hand_msg.states]
        if not np.isfinite(values).all() or np.any(values < 0.0) or np.any(values > 1.0):
            logger_mp.error("[Inspire_Controller_DFX] Invalid normalized state; ignoring sample.")
            return
        with self._state_lock:
            self.left_hand_state_array[:] = values[6:]
            self.right_hand_state_array[:] = values[:6]
            self._state_updated_at = time.monotonic()
            self._state_lost = lost
        self._state_ready.set()

    def _wait_for_hand_state(self, timeout_s: float = 15.0):
        logger_mp.info("[Inspire_Controller_DFX] Waiting for fresh rt/inspire/state...")
        if not self._state_ready.wait(timeout=timeout_s):
            mode = "simulation" if self.simulation_mode else "hardware"
            raise RuntimeError(
                f"[Inspire_Controller_DFX] Timed out waiting for rt/inspire/state in {mode} mode.\n"
                "Simulation requires the matching MuJoCo/Isaac DDS bridge to publish the same topic.\n"
                "Hardware requires DFX_inspire_service to publish rt/inspire/state.\n"
                "Or temporarily test arms only by removing --ee inspire_dfx."
            )
        with self._state_lock:
            age = time.monotonic() - self._state_updated_at
            lost = self._state_lost
        if not 0.0 <= age < 0.5 or lost is None or any(lost):
            raise RuntimeError("[Inspire_Controller_DFX] Initial hand feedback is stale or reports lost motors.")
        logger_mp.info("[Inspire_Controller_DFX] Hand state received.")

    def ctrl_dual_hand(self, left_q_target, right_q_target):
        """
        Set current left, right hand motor state target q
        """
        for idx, id in enumerate(Inspire_Left_Hand_JointIndex):             
            self.hand_msg.cmds[id].q = left_q_target[idx]         
        for idx, id in enumerate(Inspire_Right_Hand_JointIndex):             
            self.hand_msg.cmds[id].q = right_q_target[idx] 

        if self.arm_stop_event is not None and self.arm_stop_event.is_set():
            self._stop_event.set()
            return False
        if self._stop_event.is_set():
            return False
        if self.HandCmb_publisher.Write(self.hand_msg) is False:
            self._stop_event.set()
            logger_mp.error("[Inspire_Controller_DFX] DDS write failed; stopping hand publication.")
            return False
        return True
    
    def control_process(self, left_hand_array, right_hand_array, left_hand_state_array, right_hand_state_array,
                              dual_hand_data_lock = None, dual_hand_state_array = None, dual_hand_action_array = None, xr_motion_data_ready_in = None,
                              stop_event = None, glove_input = False, glove_hand_in = None,
                              glove_updated_at_in = None, glove_authorized_in = None,
                              glove_finger_valid_in = None, disable_right_ring = False):

        if glove_input:
            with self._state_lock:
                left_q_target = np.asarray(left_hand_state_array[:], dtype=np.float64)
                right_q_target = np.asarray(right_hand_state_array[:], dtype=np.float64)
            if (left_q_target.shape != (Inspire_Num_Motors,)
                    or right_q_target.shape != (Inspire_Num_Motors,)
                    or not np.isfinite(left_q_target).all()
                    or not np.isfinite(right_q_target).all()
                    or np.any(left_q_target < 0.0) or np.any(left_q_target > 1.0)
                    or np.any(right_q_target < 0.0) or np.any(right_q_target > 1.0)):
                logger_mp.error("[Inspire_Controller_DFX] Invalid measured hand state; refusing glove control.")
                return
            last_glove_action = np.concatenate((left_q_target, right_q_target))
            previous_hand_fresh = (False, False)
        else:
            left_q_target = np.full(Inspire_Num_Motors, 1.0)
            right_q_target = np.full(Inspire_Num_Motors, 1.0)

        # initialize inspire hand's cmd msg
        self.hand_msg  = MotorCmds_()
        self.hand_msg.cmds = [unitree_go_msg_dds__MotorCmd_() for _ in range(len(Inspire_Right_Hand_JointIndex) + len(Inspire_Left_Hand_JointIndex))]

        for idx, id in enumerate(Inspire_Left_Hand_JointIndex):
            self.hand_msg.cmds[id].q = 1.0
        for idx, id in enumerate(Inspire_Right_Hand_JointIndex):
            self.hand_msg.cmds[id].q = 1.0

        try:
            while stop_event is None or not stop_event.is_set():
                start_time = time.monotonic()
                if stop_event is not None and getattr(self, "arm_stop_event", None) is not None and self.arm_stop_event.is_set():
                    stop_event.set()
                    break
                with self._state_lock:
                    state_age = time.monotonic() - self._state_updated_at
                    state_lost = self._state_lost
                    state_data = np.concatenate((left_hand_state_array[:], right_hand_state_array[:]))
                if not 0.0 <= state_age < 0.5 or state_lost is None or any(state_lost):
                    logger_mp.error("[Inspire_Controller_DFX] Hand feedback stale/lost; stopping hand publication.")
                    if stop_event is not None:
                        stop_event.set()
                    break
                if glove_input:
                    if dual_hand_state_array is not None and dual_hand_action_array is not None and dual_hand_data_lock is not None:
                        with dual_hand_data_lock:
                            dual_hand_state_array[:] = state_data
                            dual_hand_action_array[:] = last_glove_action
                    authorized = bool(glove_authorized_in.value) if glove_authorized_in is not None else False
                    if glove_finger_valid_in is not None and glove_updated_at_in is not None and len(glove_updated_at_in) == 2:
                        from teleop.utils.vrtrix_glove import (
                            FINGER_NAMES, glove_sample_fresh, update_inspire_hand_target,
                        )
                        with glove_updated_at_in.get_lock():
                            hand_fresh = tuple(glove_sample_fresh(value) for value in glove_updated_at_in[:])
                            valid_fingers = tuple(bool(value) for value in glove_finger_valid_in[:])
                            hand_values = (tuple(left_hand_array[:]), tuple(right_hand_array[:]))
                        if not self.simulation_mode:
                            for hand_index, target in enumerate((left_q_target, right_q_target)):
                                if not hand_fresh[hand_index] and (previous_hand_fresh[hand_index] or not any(previous_hand_fresh)):
                                    first = hand_index * Inspire_Num_Motors
                                    target[:] = state_data[first:first + Inspire_Num_Motors]
                        if not authorized or not any(hand_fresh):
                            previous_hand_fresh = (False, False)
                            if stop_event is None:
                                time.sleep(1.0 / self.fps)
                            else:
                                stop_event.wait(1.0 / self.fps)
                            continue
                        for hand_index, target in enumerate((left_q_target, right_q_target)):
                            if not hand_fresh[hand_index]:
                                continue
                            first = hand_index * 5
                            bends = {
                                name: value
                                for index, (name, value) in enumerate(zip(FINGER_NAMES, hand_values[hand_index]))
                                if valid_fingers[first + index]
                            }
                            disabled = {"ring"} if hand_index == 1 and disable_right_ring else set()
                            if len(bends) != 5 and not disabled:
                                continue
                            next_target = update_inspire_hand_target(target, bends, disabled)
                            if not getattr(self, "simulation_mode", True):
                                # VRTRIX sends five bends, no thumb opposition measurement.
                                thumb = hand_index * Inspire_Num_Motors + 5
                                next_target[5] = target[5] if previous_hand_fresh[hand_index] else state_data[thumb]
                            target[:] = next_target
                        previous_hand_fresh = hand_fresh
                        action_data = np.concatenate((left_q_target, right_q_target))
                        if self.ctrl_dual_hand(left_q_target, right_q_target) is not False:
                            last_glove_action = action_data
                        if dual_hand_data_lock is not None and dual_hand_action_array is not None:
                            with dual_hand_data_lock:
                                dual_hand_action_array[:] = last_glove_action
                        delay = max(0.0, (1.0 / self.fps) - (time.monotonic() - start_time))
                        if stop_event is None:
                            time.sleep(delay)
                        else:
                            stop_event.wait(delay)
                        continue
                    glove_updated_at = glove_updated_at_in.value if glove_updated_at_in is not None else 0.0
                    glove_hand = glove_hand_in.value if glove_hand_in is not None else 0
                    from teleop.utils.vrtrix_glove import glove_command_allowed
                    if not glove_command_allowed(authorized, glove_hand, glove_updated_at):
                        # No glove-derived output is sent before startup authorization,
                        # while waiting for input, or after input becomes stale.
                        if stop_event is None:
                            time.sleep(1.0 / self.fps)
                        else:
                            stop_event.wait(1.0 / self.fps)
                        continue
                    source = left_hand_array if glove_hand == 1 else right_hand_array
                    with source.get_lock():
                        bends = np.asarray(source[:], dtype=float)
                    glove_values = {name: bends[idx] for idx, name in enumerate(("thumb", "index", "middle", "ring", "pinky"))}
                    from teleop.utils.vrtrix_glove import update_active_hand_targets
                    left_q_target, right_q_target = map(
                        lambda target: np.asarray(target, dtype=float),
                        update_active_hand_targets(left_q_target, right_q_target, glove_hand, glove_values),
                    )
                    # Keep an inactive hand at its established target.
                    action_data = np.concatenate((left_q_target, right_q_target))
                    if self.ctrl_dual_hand(left_q_target, right_q_target) is not False:
                        last_glove_action = action_data
                    if dual_hand_action_array is not None and dual_hand_data_lock is not None:
                        with dual_hand_data_lock:
                            dual_hand_action_array[:] = last_glove_action
                    delay = max(0.0, (1.0 / self.fps) - (time.monotonic() - start_time))
                    if stop_event is None:
                        time.sleep(delay)
                    else:
                        stop_event.wait(delay)
                    continue
                # get dual hand state
                with left_hand_array.get_lock():
                    left_hand_data  = np.array(left_hand_array[:]).reshape(25, 3).copy()
                with right_hand_array.get_lock():
                    right_hand_data = np.array(right_hand_array[:]).reshape(25, 3).copy()
                if xr_motion_data_ready_in is not None:
                    with xr_motion_data_ready_in.get_lock():
                        xr_motion_data_ready = xr_motion_data_ready_in.value
                else:
                    xr_motion_data_ready = True

                if not xr_motion_data_ready:
                    if stop_event is None:
                        time.sleep(1.0 / self.fps)
                    else:
                        stop_event.wait(1.0 / self.fps)
                    continue

                # Read left and right q_state from shared arrays

                if xr_motion_data_ready:
                    ref_left_value = left_hand_data[self.hand_retargeting.left_indices[1,:]] - left_hand_data[self.hand_retargeting.left_indices[0,:]]
                    ref_right_value = right_hand_data[self.hand_retargeting.right_indices[1,:]] - right_hand_data[self.hand_retargeting.right_indices[0,:]]

                    left_q_target  = self.hand_retargeting.left_retargeting.retarget(ref_left_value)[self.hand_retargeting.left_dex_retargeting_to_hardware]
                    right_q_target = self.hand_retargeting.right_retargeting.retarget(ref_right_value)[self.hand_retargeting.right_dex_retargeting_to_hardware]

                    # In website https://support.unitree.com/home/en/G1_developer/inspire_dfx_dexterous_hand, you can find
                    #     In the official document, the angles are in the range [0, 1] ==> 0.0: fully closed  1.0: fully open
                    # The q_target now is in radians, ranges:
                    #     - idx 0~3: 0~1.7 (1.7 = closed)
                    #     - idx 4:   0~0.5
                    #     - idx 5:  -0.1~1.3
                    # We normalize them using (max - value) / range
                    def normalize(val, min_val, max_val):
                        return np.clip((max_val - val) / (max_val - min_val), 0.0, 1.0)

                    for idx in range(Inspire_Num_Motors):
                        if idx <= 3:
                            left_q_target[idx]  = normalize(left_q_target[idx], 0.0, 1.7)
                            right_q_target[idx] = normalize(right_q_target[idx], 0.0, 1.7)
                        elif idx == 4:
                            left_q_target[idx]  = normalize(left_q_target[idx], 0.0, 0.5)
                            right_q_target[idx] = normalize(right_q_target[idx], 0.0, 0.5)
                        elif idx == 5:
                            left_q_target[idx]  = normalize(left_q_target[idx], -0.1, 1.3)
                            right_q_target[idx] = normalize(right_q_target[idx], -0.1, 1.3)

                # get dual hand action
                action_data = np.concatenate((left_q_target, right_q_target))    
                if dual_hand_state_array and dual_hand_action_array:
                    with dual_hand_data_lock:
                        dual_hand_state_array[:] = state_data
                        dual_hand_action_array[:] = action_data

                self.ctrl_dual_hand(left_q_target, right_q_target)
                current_time = time.monotonic()
                time_elapsed = current_time - start_time
                sleep_time = max(0, (1 / self.fps) - time_elapsed)
                if stop_event is None:
                    time.sleep(sleep_time)
                else:
                    stop_event.wait(sleep_time)
        finally:
            logger_mp.info("Inspire_Controller_DFX has been closed.")

    def stop(self, timeout=1.0):
        stop_event = getattr(self, "_stop_event", None)
        if stop_event is None:
            return True
        stop_event.set()
        worker = getattr(self, "hand_control_worker", None)
        if worker is not None and worker.is_alive():
            worker.join(timeout)
        stopped = worker is None or not worker.is_alive()
        if not stopped:
            logger_mp.error(f"[Inspire_Controller_DFX] worker did not stop within {timeout}s.")
            return False
        for name in ("HandCmb_publisher", "HandState_subscriber"):
            endpoint = getattr(self, name, None)
            if endpoint is not None:
                setattr(self, name, None)
                try:
                    endpoint.Close()
                except Exception as exc:
                    logger_mp.error(f"[Inspire_Controller_DFX] Failed to close {name}: {exc}")
                    stopped = False
        return stopped

    close = stop



kTopicInspireFTPLeftCommand   = "rt/inspire_hand/ctrl/l"
kTopicInspireFTPRightCommand  = "rt/inspire_hand/ctrl/r"
kTopicInspireFTPLeftState  = "rt/inspire_hand/state/l"
kTopicInspireFTPRightState = "rt/inspire_hand/state/r"

class Inspire_Controller_FTP:
    def __init__(self, left_hand_array, right_hand_array, dual_hand_data_lock = None, dual_hand_state_array = None,
                       dual_hand_action_array = None, fps = 100.0, Unit_Test = False, simulation_mode = False, xr_motion_data_ready_in = None):
        logger_mp.info("Initialize Inspire_Controller_FTP...")
        from teleop.robot_control.hand_retargeting import HandRetargeting, HandType
        from inspire_sdkpy import inspire_dds  # lazy import
        import inspire_sdkpy.inspire_hand_defaut as inspire_hand_default
        self.inspire_hand_default = inspire_hand_default
        self.fps = fps
        self.Unit_Test = Unit_Test
        self.simulation_mode = simulation_mode
        if not self.Unit_Test:
            self.hand_retargeting = HandRetargeting(HandType.INSPIRE_HAND)
        else:
            self.hand_retargeting = HandRetargeting(HandType.INSPIRE_HAND_Unit_Test)


        # Initialize hand command publishers
        self.LeftHandCmd_publisher = ChannelPublisher(kTopicInspireFTPLeftCommand, inspire_dds.inspire_hand_ctrl)
        self.LeftHandCmd_publisher.Init()
        self.RightHandCmd_publisher = ChannelPublisher(kTopicInspireFTPRightCommand, inspire_dds.inspire_hand_ctrl)
        self.RightHandCmd_publisher.Init()

        # Initialize hand state subscribers
        self.LeftHandState_subscriber = ChannelSubscriber(kTopicInspireFTPLeftState, inspire_dds.inspire_hand_state)
        self.LeftHandState_subscriber.Init() # Consider using callback if preferred: Init(callback_func, period_ms)
        self.RightHandState_subscriber = ChannelSubscriber(kTopicInspireFTPRightState, inspire_dds.inspire_hand_state)
        self.RightHandState_subscriber.Init()

        # Shared Arrays for hand states ([0,1] normalized values)
        self.left_hand_state_array  = Array('d', Inspire_Num_Motors, lock=True)
        self.right_hand_state_array = Array('d', Inspire_Num_Motors, lock=True)

        # Initialize subscribe thread
        self.subscribe_state_thread = threading.Thread(target=self._subscribe_hand_state)
        self.subscribe_state_thread.daemon = True
        self.subscribe_state_thread.start()

        # Wait for initial DDS messages (optional, but good for ensuring connection)
        wait_count = 0
        while not (any(self.left_hand_state_array) or any(self.right_hand_state_array)):
            if wait_count % 100 == 0: # Print every second
                logger_mp.info(f"[Inspire_Controller_FTP] Waiting to subscribe to hand states from DDS (L: {any(self.left_hand_state_array)}, R: {any(self.right_hand_state_array)})...")
            time.sleep(0.01)
            wait_count += 1
            if wait_count > 500: # Timeout after 5 seconds
                logger_mp.warning("[Inspire_Controller_FTP] Warning: Timeout waiting for initial hand states. Proceeding anyway.")
                break
        logger_mp.info("[Inspire_Controller_FTP] Initial hand states received or timeout.")

        hand_control_process = Process(target=self.control_process, args=(left_hand_array, right_hand_array, self.left_hand_state_array, self.right_hand_state_array,
                                                                          dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, xr_motion_data_ready_in))
        hand_control_process.daemon = True
        hand_control_process.start()

        logger_mp.info("Initialize Inspire_Controller_FTP OK!\n")

    def _subscribe_hand_state(self):
        logger_mp.info("[Inspire_Controller_FTP] Subscribe thread started.")
        while True:
            # Left Hand
            left_state_msg = self.LeftHandState_subscriber.Read()
            if left_state_msg is not None:
                if hasattr(left_state_msg, 'angle_act') and len(left_state_msg.angle_act) == Inspire_Num_Motors:
                    with self.left_hand_state_array.get_lock():
                        for i in range(Inspire_Num_Motors):
                            self.left_hand_state_array[i] = left_state_msg.angle_act[i] / 1000.0
                else:
                    logger_mp.warning(f"[Inspire_Controller_FTP] Received left_state_msg but attributes are missing or incorrect. Type: {type(left_state_msg)}, Content: {str(left_state_msg)[:100]}")
            # Right Hand
            right_state_msg = self.RightHandState_subscriber.Read()
            if right_state_msg is not None:
                if hasattr(right_state_msg, 'angle_act') and len(right_state_msg.angle_act) == Inspire_Num_Motors:
                    with self.right_hand_state_array.get_lock():
                        for i in range(Inspire_Num_Motors):
                            self.right_hand_state_array[i] = right_state_msg.angle_act[i] / 1000.0
                else:
                    logger_mp.warning(f"[Inspire_Controller_FTP] Received right_state_msg but attributes are missing or incorrect. Type: {type(right_state_msg)}, Content: {str(right_state_msg)[:100]}")

            time.sleep(0.002)

    def _send_hand_command(self, left_angle_cmd_scaled, right_angle_cmd_scaled):
        """
        Send scaled angle commands [0-1000] to both hands.
        """
        # Left Hand Command
        left_cmd_msg = self.inspire_hand_default.get_inspire_hand_ctrl()
        left_cmd_msg.angle_set = left_angle_cmd_scaled
        left_cmd_msg.mode = 0b0001 # Mode 1: Angle control
        self.LeftHandCmd_publisher.Write(left_cmd_msg)

        # Right Hand Command
        right_cmd_msg = self.inspire_hand_default.get_inspire_hand_ctrl()
        right_cmd_msg.angle_set = right_angle_cmd_scaled
        right_cmd_msg.mode = 0b0001 # Mode 1: Angle control
        self.RightHandCmd_publisher.Write(right_cmd_msg)

        # 临时打开前 N 次的 log
        if not hasattr(self, "_debug_count"):
            self._debug_count = 0
        if self._debug_count < 50:
            logger_mp.info(f"[Inspire_Controller_FTP] Publish cmd L={left_angle_cmd_scaled} R={right_angle_cmd_scaled} ")
            self._debug_count += 1


    def control_process(self, left_hand_array, right_hand_array, left_hand_state_array, right_hand_state_array,
                              dual_hand_data_lock = None, dual_hand_state_array = None, dual_hand_action_array = None, xr_motion_data_ready_in = None):
        logger_mp.info("[Inspire_Controller_FTP] Control process started.")
        self.running = True

        left_q_target  = np.full(Inspire_Num_Motors, 1.0)
        right_q_target = np.full(Inspire_Num_Motors, 1.0)

        try:
            while self.running:
                start_time = time.time()
                # get dual hand state
                with left_hand_array.get_lock():
                    left_hand_data  = np.array(left_hand_array[:]).reshape(25, 3).copy()
                with right_hand_array.get_lock():
                    right_hand_data = np.array(right_hand_array[:]).reshape(25, 3).copy()
                if xr_motion_data_ready_in is not None:
                    with xr_motion_data_ready_in.get_lock():
                        xr_motion_data_ready = xr_motion_data_ready_in.value
                else:
                    xr_motion_data_ready = True

                # Read left and right q_state from shared arrays
                state_data = np.concatenate((np.array(left_hand_state_array[:]), np.array(right_hand_state_array[:])))

                if xr_motion_data_ready:
                    ref_left_value = left_hand_data[self.hand_retargeting.left_indices[1,:]] - left_hand_data[self.hand_retargeting.left_indices[0,:]]
                    ref_right_value = right_hand_data[self.hand_retargeting.right_indices[1,:]] - right_hand_data[self.hand_retargeting.right_indices[0,:]]

                    left_q_target  = self.hand_retargeting.left_retargeting.retarget(ref_left_value)[self.hand_retargeting.left_dex_retargeting_to_hardware]
                    right_q_target = self.hand_retargeting.right_retargeting.retarget(ref_right_value)[self.hand_retargeting.right_dex_retargeting_to_hardware]

                    def normalize(val, min_val, max_val):
                        return np.clip((max_val - val) / (max_val - min_val), 0.0, 1.0)

                    for idx in range(Inspire_Num_Motors):
                        if idx <= 3:
                            left_q_target[idx]  = normalize(left_q_target[idx], 0.0, 1.7)
                            right_q_target[idx] = normalize(right_q_target[idx], 0.0, 1.7)
                        elif idx == 4:
                            left_q_target[idx]  = normalize(left_q_target[idx], 0.0, 0.5)
                            right_q_target[idx] = normalize(right_q_target[idx], 0.0, 0.5)
                        elif idx == 5:
                            left_q_target[idx]  = normalize(left_q_target[idx], -0.1, 1.3)
                            right_q_target[idx] = normalize(right_q_target[idx], -0.1, 1.3)

                scaled_left_cmd = [int(np.clip(val * 1000, 0, 1000)) for val in left_q_target]
                scaled_right_cmd = [int(np.clip(val * 1000, 0, 1000)) for val in right_q_target]

                # get dual hand action
                action_data = np.concatenate((left_q_target, right_q_target))
                if dual_hand_state_array and dual_hand_action_array:
                    with dual_hand_data_lock:
                        dual_hand_state_array[:] = state_data
                        dual_hand_action_array[:] = action_data

                self._send_hand_command(scaled_left_cmd, scaled_right_cmd)
                current_time = time.time()
                time_elapsed = current_time - start_time
                sleep_time = max(0, (1 / self.fps) - time_elapsed)
                time.sleep(sleep_time)
        finally:
            logger_mp.info("Inspire_Controller_FTP has been closed.")

# Update hand state, according to the official documentation:
# 1. https://support.unitree.com/home/en/G1_developer/inspire_dfx_dexterous_hand
# 2. https://support.unitree.com/home/en/G1_developer/inspire_ftp_dexterity_hand
# the state sequence is as shown in the table below
# ┌──────┬───────┬──────┬────────┬────────┬────────────┬────────────────┬───────┬──────┬────────┬────────┬────────────┬────────────────┐
# │ Id   │   0   │  1   │   2    │   3    │     4      │       5        │   6   │  7   │   8    │   9    │    10      │       11       │
# ├──────┼───────┼──────┼────────┼────────┼────────────┼────────────────┼───────┼──────┼────────┼────────┼────────────┼────────────────┤
# │      │                    Right Hand                                │                   Left Hand                                  │
# │Joint │ pinky │ ring │ middle │ index  │ thumb-bend │ thumb-rotation │ pinky │ ring │ middle │ index  │ thumb-bend │ thumb-rotation │
# └──────┴───────┴──────┴────────┴────────┴────────────┴────────────────┴───────┴──────┴────────┴────────┴────────────┴────────────────┘
class Inspire_Right_Hand_JointIndex(IntEnum):
    kRightHandPinky = 0
    kRightHandRing = 1
    kRightHandMiddle = 2
    kRightHandIndex = 3
    kRightHandThumbBend = 4
    kRightHandThumbRotation = 5

class Inspire_Left_Hand_JointIndex(IntEnum):
    kLeftHandPinky = 6
    kLeftHandRing = 7
    kLeftHandMiddle = 8
    kLeftHandIndex = 9
    kLeftHandThumbBend = 10
    kLeftHandThumbRotation = 11
