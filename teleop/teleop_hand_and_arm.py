import time
import argparse
import numpy as np
from multiprocessing import Value, Array, Lock
import threading
import logging_mp
logging_mp.basicConfig(level=logging_mp.INFO)
logger_mp = logging_mp.getLogger(__name__)

import os 
import sys
current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir = os.path.dirname(current_dir)
sys.path.insert(0, os.path.join(current_dir, "televuer", "src"))
sys.path.append(parent_dir)

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher # dds
from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__WirelessController_
from televuer import TeleVuerWrapper
from teleop.robot_control.robot_arm import G1_29_ArmController, G1_23_ArmController, H1_2_ArmController, H1_ArmController, H2_ArmController
from teleop.robot_control.robot_arm_ik import G1_29_ArmIK, G1_23_ArmIK, H1_2_ArmIK, H1_ArmIK, H2_ArmIK
from teleimager.image_client import ImageClient
from teleop.utils.episode_writer import EpisodeWriter
from teleop.utils.ipc import IPC_Server
from teleop.utils.motion_switcher import MotionSwitcher, LocoClientWrapper
from teleop.utils.controller_locomotion import CONTROLLER_INPUT_TIMEOUT, apply_controller_locomotion, controller_locomotion_enabled, controller_tracking_fresh, controller_velocity, fill_duet_wireless_controller
from teleop.utils.xr_tracking_fallback import resolve_arm_ik_target, xr_arm_poses_valid, xr_tracking_ok
from teleop.utils.unitree_remote_monitor import UnitreeRemoteMonitor
from sshkeyboard import listen_keyboard, stop_listening

# for simulation
from unitree_sdk2py.core.channel import ChannelPublisher
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

def publish_reset_category(category: int, publisher): # Scene Reset signal
    msg = String_(data=str(category))
    publisher.Write(msg)
    logger_mp.info(f"published reset category: {category}")

# state transition
START          = False  # Enable to start robot following VR user motion
STOP           = False  # Enable to begin system exit procedure
READY          = False  # Ready to (1) enter START state, (2) enter RECORD_RUNNING state
RECORD_RUNNING = False  # True if [Recording]
RECORD_TOGGLE  = False  # Toggle recording state
EXIT_REASON = None
#  -------        ---------                -----------                -----------            ---------
#   state          [Ready]      ==>        [Recording]     ==>         [AutoSave]     -->     [Ready]
#  -------        ---------      |         -----------      |         -----------      |     ---------
#   START           True         |manual      True          |manual      True          |        True
#   READY           True         |set         False         |set         False         |auto    True
#   RECORD_RUNNING  False        |to          True          |to          False         |        False
#                                ∨                          ∨                          ∨
#   RECORD_TOGGLE   False       True          False        True          False                  False
#  -------        ---------                -----------                 -----------            ---------
#  ==> manual: when READY is True, set RECORD_TOGGLE=True to transition.
#  --> auto  : Auto-transition after saving data.

def on_press(key):
    global STOP, START, RECORD_TOGGLE, EXIT_REASON
    if key == 'r':
        START = True
    elif key == 'q':
        START = False
        STOP = True
        EXIT_REASON = "keyboard_quit"
    elif key == 's' and START == True:
        RECORD_TOGGLE = True
    else:
        logger_mp.warning(f"[on_press] {key} was pressed, but no action is defined for this key.")

def get_state() -> dict:
    """Return current heartbeat state"""
    global START, STOP, RECORD_RUNNING, READY
    return {
        "START": START,
        "STOP": STOP,
        "READY": READY,
        "RECORD_RUNNING": RECORD_RUNNING,
    }


def _restore_g1_mode(motion_switcher, arm, motion_mode, simulation_mode,
                     debug_mode_was_entered, arm_stopped):
    if arm not in ("G1_29", "G1_23") or motion_mode or simulation_mode or not debug_mode_was_entered:
        return False
    if not arm_stopped:
        logger_mp.error("Skipping G1 mode restoration because arm controller threads are still running.")
        return False

    status, result = motion_switcher.Exit_Debug_Mode()
    if status == 0 and result and result.get("name") == "ai":
        logger_mp.info("Restore G1 mode: Success (verified mode: ai)")
        return True

    logger_mp.error(f"Restore G1 mode: Failed (status={status}, result={result})")
    return False


def check_control_workers(arm, dfx, *, require_arm_publisher=True):
    if arm is not None and (arm._stop_event.is_set() or not arm.subscribe_thread.is_alive()
                            or (require_arm_publisher and (arm.publish_thread is None or not arm.publish_thread.is_alive()))):
        if dfx is not None:
            dfx._stop_event.set()
        raise RuntimeError("Arm feedback or publisher stopped, ending teleoperation")
    if dfx is not None and (dfx._stop_event.is_set() or not dfx.hand_control_worker.is_alive()):
        raise RuntimeError("Inspire DFX worker stopped, ending teleoperation")


def hardware_authorization_error(arm, simulation_mode, authorized, confirmed_mode,
                                inspire_dfx=False, real_glove=False):
    g1_glove = real_glove and inspire_dfx and arm in ("G1_23", "G1_29")
    if simulation_mode or (not g1_glove and arm not in ("H1", "H1_2")):
        if authorized or confirmed_mode is not None:
            return "hardware authorization options apply only to physical H1/H1-2 or G1 glove runs"
        return None
    if not authorized:
        return f"physical {arm} movement is disabled; pass --authorize-hardware-movement after onsite safety checks"
    if confirmed_mode != arm:
        return f"physical {arm} requires --confirm-hardware-mode {arm}"
    if arm == "H1_2" and inspire_dfx:
        return "official DFX service documents H1/G1 only; H1-2 hand compatibility is unconfirmed and blocked"
    return None


def require_h1_low_level_mode():
    status, result = MotionSwitcher().msc.CheckMode()
    if status != 0 or not isinstance(result, dict) or result.get("name") != "":
        raise RuntimeError(
            f"H1 requires Develop mode with no active motion service (CheckMode status={status}, result={result})."
        )


def h1_seated_tracking_deadline(tele_data):
    if not (tele_data.left_controller_data_updated_at > 0.0
            and tele_data.right_controller_data_updated_at > 0.0
            and controller_tracking_fresh(tele_data)
            and xr_arm_poses_valid(tele_data.left_wrist_pose, tele_data.right_wrist_pose)):
        raise RuntimeError("H1 seated mode requires fresh, valid tracking from both Quest controllers.")
    return min(tele_data.left_controller_data_updated_at,
               tele_data.right_controller_data_updated_at) + CONTROLLER_INPUT_TIMEOUT


def quest_tracking_deadline(tele_data, timeout, now):
    stamps = (tele_data.left_controller_data_updated_at, tele_data.right_controller_data_updated_at)
    if tele_data.motion_data_ready and all(stamp is not None and stamp > 0 and 0 <= now - stamp < timeout
                                           for stamp in stamps):
        return min(stamps) + timeout
    return None


def record_color_frames(binocular, head_img, left_wrist_img, right_wrist_img):
    colors = {}
    if head_img is not None and head_img.bgr is not None:
        if binocular:
            middle = head_img.bgr.shape[1] // 2
            colors.update(color_0=head_img.bgr[:, :middle], color_1=head_img.bgr[:, middle:])
        else:
            colors["color_0"] = head_img.bgr
    wrist_index = 2 if binocular else 1
    for index, image in enumerate((left_wrist_img, right_wrist_img), start=wrist_index):
        if image is not None and image.bgr is not None:
            colors[f"color_{index}"] = image.bgr
    return colors


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    # basic control parameters
    parser.add_argument('--frequency', type = float, default = 30.0, help = 'control and record \'s frequency')
    parser.add_argument('--input-mode', type=str, choices=['hand', 'controller', 'hybrid', 'body-controller'], default='hand', help='Select XR device input tracking source')
    parser.add_argument('--display-mode', type=str, choices=['immersive', 'ego', 'pass-through'], default='immersive', help='Select XR device display mode')
    parser.add_argument('--arm', type=str, choices=['G1_29', 'G1_23', 'H1_2', 'H1', 'H2'], default='G1_29', help='Select arm controller')
    parser.add_argument('--arm-reach-gain', type=float, default=1.0,
                        help='Shoulder-relative wrist reach gain for G1_29, H1 and H1_2 (default 1.0 preserves each solver mapping)')
    parser.add_argument('--ee', type=str, choices=['dex1', 'dex3', 'inspire_ftp', 'inspire_dfx', 'brainco'], help='Select end effector controller')
    parser.add_argument('--glove-port', type=int, help='VRTRIX UDP port; requires controller input and Inspire DFX.')
    parser.add_argument('--disable-right-ring', action='store_true',
                        help='Ignore right ring measurements and command that finger fully open (use with the sender option).')
    parser.add_argument('--enable-real-glove', action='store_true', help='Explicitly enable live VRTRIX-to-Inspire hand commands.')
    parser.add_argument('--hands-only', action='store_true', help='Disable arm IK and arm command publication; requires VRTRIX Inspire DFX.')
    parser.add_argument('--h1-seated', action='store_true',
                        help='Use H1 arms and VRTRIX Inspire hands on a supported seated H1 with locomotion off.')
    # network parameters
    parser.add_argument('--img-server-ip', type=str, default='192.168.123.164', help='IP address of image server, used by teleimager and televuer')
    parser.add_argument('--image-transport', choices=['auto', 'webrtc', 'zmq'], default='auto',
                        help='Image transport to XR. Use zmq to bypass browser WebRTC attachment issues.')
    parser.add_argument('--network-interface', type=str, default=None, help='Network interface for DDS; defaults to lo with --sim and SDK default otherwise.')
    # mode flags
    parser.add_argument('--motion', action = 'store_true', help = 'Enable motion control mode')   
    parser.add_argument('--locomotion-input', choices=['quest', 'unitree', 'none'], default='quest',
                        help='Select locomotion input source (default: quest)')
    parser.add_argument('--locomotion-rpc-timeout', type=float, default=0.1,
                        help='Bounded LocoClient RPC timeout in seconds (0.01 to 0.5).')
    parser.add_argument('--headless', action='store_true', help='Enable headless mode (no display)')
    parser.add_argument('--sim', action = 'store_true', help = 'Enable isaac simulation mode')
    parser.add_argument('--authorize-hardware-movement', action='store_true',
                        help='Explicitly authorize physical H1/H1-2 or G1 glove movement for this run.')
    parser.add_argument('--confirm-hardware-mode', choices=['H1', 'H1_2', 'G1_23', 'G1_29'],
                        help='Confirm the selected robot is in the vendor-approved low-level arm mode and onsite recovery procedure is ready.')
    parser.add_argument('--ipc', action = 'store_true', help = 'Enable IPC server to handle input; otherwise enable sshkeyboard')
    parser.add_argument('--affinity', action = 'store_true', help = 'Enable high priority and set CPU affinity mode')
    parser.add_argument('--return-arms-home-on-exit', action='store_true',
                        help='Move arms to zero on exit after a clean operator stop; requires adequate clearance.')
    parser.add_argument('--quest-timeout', type=float,
                        help='Opt-in stationary G1_23 Quest controller freshness timeout in seconds (0 < t <= 1).')
    # record mode and task info
    parser.add_argument('--record', action = 'store_true', help = 'Enable data recording mode')
    parser.add_argument('--task-dir', type = str, default = './utils/data/', help = 'path to save data')
    parser.add_argument('--task-name', type = str, default = 'pick cube', help = 'task file name for recording')
    parser.add_argument('--task-goal', type = str, default = 'pick up cube.', help = 'task goal for recording at json file')
    parser.add_argument('--task-desc', type = str, default = 'task description', help = 'task description for recording at json file')
    parser.add_argument('--task-steps', type = str, default = 'step1: do this; step2: do that;', help = 'task steps for recording at json file')

    args = parser.parse_args()
    if not np.isfinite(args.frequency) or args.frequency <= 0:
        parser.error("--frequency must be finite and greater than zero")
    if not 0.01 <= args.locomotion_rpc_timeout <= 0.5:
        parser.error("--locomotion-rpc-timeout must be between 0.01 and 0.5 seconds")
    if args.sim and args.network_interface not in (None, "lo"):
        parser.error("--sim requires the loopback DDS interface 'lo'")
    if args.sim and args.motion:
        parser.error("--motion cannot be used with --sim; MuJoCo does not provide G1 LocoClient")
    if args.arm == "H1" and args.motion:
        parser.error("H1 uses low-level arm control and does not support --motion")
    if args.glove_port is not None:
        if not 1 <= args.glove_port <= 65535:
            parser.error("--glove-port must be between 1 and 65535")
        if args.input_mode != "controller" or args.ee != "inspire_dfx":
            parser.error("--glove-port requires --input-mode controller --ee inspire_dfx")
        if not args.sim and not args.enable_real_glove:
            parser.error("live VRTRIX hand control requires --enable-real-glove")
        if not args.sim and args.arm not in ("H1", "H1_2", "G1_23", "G1_29"):
            parser.error("live VRTRIX hand control requires a supported G1 or H1 variant")
    elif args.enable_real_glove:
        parser.error("--enable-real-glove requires --glove-port")
    if args.hands_only and (args.ee != "inspire_dfx" or args.glove_port is None):
        parser.error("--hands-only requires --ee inspire_dfx --glove-port")
    if args.h1_seated and (args.arm != "H1" or args.glove_port is None
                           or args.locomotion_input != "none" or args.hands_only
                           or args.return_arms_home_on_exit):
        parser.error("--h1-seated requires --arm H1 --glove-port and --locomotion-input none, "
                     "and cannot be combined with --hands-only or --return-arms-home-on-exit")
    authorization_error = hardware_authorization_error(
        args.arm, args.sim, args.authorize_hardware_movement,
        args.confirm_hardware_mode, inspire_dfx=args.ee == "inspire_dfx",
        real_glove=args.enable_real_glove,
    )
    if authorization_error:
        parser.error(authorization_error)
    if args.input_mode == "body-controller" and args.ee:
        parser.error("--input-mode body-controller is arms-only and cannot be combined with --ee")
    hand_tracking_input = args.input_mode in ('hand', 'hybrid')
    body_tracking_input = args.input_mode == 'body-controller'
    controller_locomotion = not args.hands_only and controller_locomotion_enabled(args.motion, args.arm, args.locomotion_input)
    if args.quest_timeout is not None and (
        not 0 < args.quest_timeout <= 1 or args.arm != "G1_23"
        or args.input_mode != "controller" or controller_locomotion or args.hands_only
    ):
        parser.error("--quest-timeout requires stationary G1_23 controller input with arms enabled")
    defer_g1_23_start = not args.sim and args.arm == "G1_23" and not args.hands_only
    if (args.quest_timeout is None and defer_g1_23_start and args.glove_port is not None
            and not controller_locomotion):
        args.quest_timeout = CONTROLLER_INPUT_TIMEOUT
    duet_sim = (
        args.sim and args.arm == "G1_23" and body_tracking_input
        and args.locomotion_input == "quest"
    )
    logger_mp.info(f"Locomotion source: {args.locomotion_input.upper()}")
    logger_mp.debug(f"args: {args}")

    arm_ctrl = ipc_server = listen_keyboard_thread = glove_socket = None
    img_client = tv_wrapper = sim_state_subscriber = recorder = None
    motion_switcher = ee_ctrl = remote_monitor = loco_wrapper = None
    duet_wireless_publisher = duet_wireless_message = reset_pose_publisher = None
    debug_mode_was_entered = False
    glove_updated_at = Array('d', 2, lock=True) if args.glove_port is not None else None
    glove_finger_valid = Array('b', 10, lock=True) if args.glove_port is not None else None
    glove_authorized = Value('b', False, lock=True) if args.glove_port is not None else None

    def on_control_key(key):
        on_press(key)
        if STOP and args.h1_seated:
            if arm_ctrl is not None:
                arm_ctrl._stop_event.set()
            if ee_ctrl is not None:
                ee_ctrl._stop_event.set()

    def on_terminate(_signum, _frame):
        global STOP, EXIT_REASON
        STOP = True
        EXIT_REASON = "signal"
        if args.arm == "G1_23" and arm_ctrl is not None:
            arm_ctrl._stop_event.set()
        if args.ee == "inspire_dfx" and ee_ctrl is not None:
            ee_ctrl._stop_event.set()

    try:
        import signal
        signal.signal(signal.SIGTERM, on_terminate)
        # setup dds communication domains id
        if args.sim:
            ChannelFactoryInitialize(1, networkInterface=args.network_interface or "lo")
        else:
            ChannelFactoryInitialize(0, networkInterface=args.network_interface)

        if args.locomotion_input == "unitree" and args.arm.startswith("G1"):
            remote_monitor = UnitreeRemoteMonitor(logger=logger_mp).start()

        if args.glove_port is not None:
            from teleop.utils.vrtrix_glove import open_glove_socket
            glove_socket = open_glove_socket(args.glove_port)

        if duet_sim:
            duet_wireless_publisher = ChannelPublisher("rt/wirelesscontroller", WirelessController_)
            duet_wireless_publisher.Init()
            duet_wireless_message = unitree_go_msg_dds__WirelessController_()
            duet_wireless_message.ry = 0.73
            duet_wireless_publisher.Write(duet_wireless_message)

        # ipc communication mode. client usage: see utils/ipc.py
        if args.ipc:
            ipc_server = IPC_Server(on_press=on_control_key, get_state=get_state)
            ipc_server.start()
        # sshkeyboard communication mode
        else:
            listen_keyboard_thread = threading.Thread(target=listen_keyboard, 
                                                      kwargs={"on_press": on_control_key, "until": None, "sequential": False},
                                                      daemon=True)
            listen_keyboard_thread.start()

        # Passthrough uses Quest's cameras directly and does not need an image server.
        if args.display_mode == 'pass-through':
            img_client = None
            camera_config = {
                name: {'enable_zmq': False, 'enable_webrtc': False, 'binocular': True,
                       'image_shape': (480, 1280), 'webrtc_port': 0}
                for name in ('head_camera', 'left_wrist_camera', 'right_wrist_camera')
            }
        else:
            img_client = ImageClient(host=args.img_server_ip, request_bgr=True)
            camera_config = img_client.get_cam_config()
            logger_mp.debug(f"Camera config: {camera_config}")
        head_camera_config = camera_config['head_camera']
        use_webrtc = head_camera_config['enable_webrtc']
        use_zmq = head_camera_config['enable_zmq']
        if args.image_transport == 'webrtc':
            if not use_webrtc:
                raise ValueError("WebRTC is disabled in the image server camera config.")
            use_zmq = False
        elif args.image_transport == 'zmq':
            if not use_zmq:
                raise ValueError("ZMQ is disabled in the image server camera config.")
            use_webrtc = False
        xr_need_local_img = not (args.display_mode == 'pass-through' or use_webrtc)
        logger_mp.info(
            f"XR image transport: {'none' if args.display_mode == 'pass-through' else 'webrtc' if use_webrtc else 'zmq'}"
        )

        # televuer_wrapper: obtain hand pose data from the XR device and transmit the robot's head camera image to the XR device.
        tv_wrapper = TeleVuerWrapper(use_hand_tracking=hand_tracking_input,
                                     use_body_tracking=body_tracking_input,
                                     use_controller_input=args.input_mode in ("controller", "hybrid", "body-controller") or controller_locomotion,
                                     binocular=camera_config['head_camera']['binocular'],
                                     img_shape=camera_config['head_camera']['image_shape'],
                                     # maybe should decrease fps for better performance?
                                     # https://github.com/unitreerobotics/xr_teleoperate/issues/172
                                     # display_fps=camera_config['head_camera']['fps'] ? args.frequency? 30.0?
                                     display_mode=args.display_mode,
                                     zmq=use_zmq,
                                     webrtc=use_webrtc,
                                     webrtc_url=f"https://{args.img_server_ip}:{head_camera_config['webrtc_port']}/offer",
                                     arm_reference_mode="head_yaw"
                                     )
        
        # motion mode (G1: Regular mode R1+X, not Running mode R2+A)
        if args.motion:
            if controller_locomotion:
                loco_wrapper = LocoClientWrapper(rpc_timeout_s=args.locomotion_rpc_timeout)
        else:
            if args.sim:
                logger_mp.info("Simulation mode: skip physical robot debug-mode switch.")
            elif args.arm == "H1":
                if not args.hands_only and not args.h1_seated:
                    require_h1_low_level_mode()
            elif not args.hands_only and not defer_g1_23_start:
                motion_switcher = MotionSwitcher()
                status, result = motion_switcher.Enter_Debug_Mode()
                debug_mode_was_entered = (
                    status == 0 and isinstance(result, dict) and result.get("name") == ""
                )
                if debug_mode_was_entered:
                    logger_mp.info("Enter debug mode: Success")
                else:
                    raise RuntimeError(
                        f"Enter debug mode failed (status={status}, result={result}); "
                        "aborting before low-level arm control starts."
                    )

        # arm
        if args.hands_only:
            arm_ik = arm_ctrl = None
        elif args.arm == "G1_29":
            arm_ik = G1_29_ArmIK(reach_gain=args.arm_reach_gain)
            arm_ctrl = G1_29_ArmController(motion_mode=args.motion, simulation_mode=args.sim)
        elif args.arm == "G1_23":
            arm_ik = G1_23_ArmIK()
            arm_ctrl = G1_23_ArmController(
                motion_mode=args.motion,
                simulation_mode=args.sim,
                lowcmd_topic="rt/arm_targets" if duet_sim else None,
                watchdog_timeout=args.quest_timeout,
                defer_start=defer_g1_23_start or args.quest_timeout is not None,
            )
        elif args.arm == "H1_2":
            arm_ik = H1_2_ArmIK(reach_gain=args.arm_reach_gain)
            arm_ctrl = H1_2_ArmController(motion_mode=args.motion, simulation_mode=args.sim)
        elif args.arm == "H1":
            arm_ik = H1_ArmIK(reach_gain=args.arm_reach_gain)
            arm_ctrl = H1_ArmController(simulation_mode=args.sim, seated=args.h1_seated)
        elif args.arm == "H2":
            arm_ik = H2_ArmIK()
            arm_ctrl = H2_ArmController(motion_mode=args.motion, simulation_mode=args.sim)

        # end-effector
        xr_motion_data_ready = Value('b', False, lock=True)        # [input] whether XR hand/controller motion data has arrived
        if args.ee in ("inspire_ftp", "inspire_dfx") and args.input_mode == "controller" and not (args.ee == "inspire_dfx" and args.glove_port is not None):
            raise ValueError(f"{args.ee} does not support controller input mode.")
        elif args.ee == "dex3" and args.input_mode == "controller":
            from teleop.robot_control.robot_hand_unitree import Dex3_Controller_Button_Controller
            left_dex3_trigger_value = Value('d', 0.0, lock=True)
            right_dex3_trigger_value = Value('d', 0.0, lock=True)
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 14, lock=False)
            dual_hand_action_array = Array('d', 14, lock=False)
            ee_ctrl = Dex3_Controller_Button_Controller(
                left_dex3_trigger_value,
                right_dex3_trigger_value,
                dual_hand_data_lock,
                dual_hand_state_array,
                dual_hand_action_array,
                simulation_mode=args.sim,
                xr_motion_data_ready_in=xr_motion_data_ready,
            )
        elif args.ee == "dex3":
            from teleop.robot_control.robot_hand_unitree import Dex3_1_Controller
            left_hand_pos_array = Array('d', 75, lock = True)      # [input]
            right_hand_pos_array = Array('d', 75, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 14, lock = False)   # [output] current left, right hand state(14) data.
            dual_hand_action_array = Array('d', 14, lock = False)  # [output] current left, right hand action(14) data.
            ee_ctrl = Dex3_1_Controller(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock,
                                          dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "dex1":
            from teleop.robot_control.robot_hand_unitree import Dex1_1_Gripper_Controller
            left_gripper_value = Value('d', 0.0, lock=True)        # [input]
            right_gripper_value = Value('d', 0.0, lock=True)       # [input]
            dual_gripper_data_lock = Lock()
            dual_gripper_state_array = Array('d', 2, lock=False)   # current left, right gripper state(2) data.
            dual_gripper_action_array = Array('d', 2, lock=False)  # current left, right gripper action(2) data.
            ee_ctrl = Dex1_1_Gripper_Controller(left_gripper_value, right_gripper_value, dual_gripper_data_lock,
                                                     dual_gripper_state_array, dual_gripper_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "inspire_dfx":
            from teleop.robot_control.robot_hand_inspire import Inspire_Controller_DFX
            hand_input_size = 5 if args.glove_port is not None else 75
            left_hand_pos_array = Array('d', hand_input_size, lock = True)      # [input]
            right_hand_pos_array = Array('d', hand_input_size, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            ee_ctrl = Inspire_Controller_DFX(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready,
                                             arm_stop_event=arm_ctrl._stop_event if arm_ctrl is not None and (not args.sim or args.h1_seated) else None,
                                             glove_input=args.glove_port is not None,
                                             glove_updated_at_in=glove_updated_at,
                                             glove_finger_valid_in=glove_finger_valid,
                                             glove_authorized_in=glove_authorized,
                                             disable_right_ring=args.disable_right_ring)
        elif args.ee == "inspire_ftp":
            from teleop.robot_control.robot_hand_inspire import Inspire_Controller_FTP
            left_hand_pos_array = Array('d', 75, lock = True)      # [input]
            right_hand_pos_array = Array('d', 75, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            ee_ctrl = Inspire_Controller_FTP(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "brainco" and hand_tracking_input:
            from teleop.robot_control.robot_hand_brainco import Brainco_Controller_hand
            left_hand_pos_array = Array('d', 75, lock = True)      # [input]
            right_hand_pos_array = Array('d', 75, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            ee_ctrl = Brainco_Controller_hand(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock,
                                                dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "brainco" and args.input_mode == "controller":
            from teleop.robot_control.robot_hand_brainco import Brainco_Controller_ctrl
            left_gripper_trigger_in = Value('d', 10.0, lock=True)  # [input]
            left_gripper_squeeze_in = Value('d', 0.0, lock=True)   # [input]
            right_gripper_trigger_in = Value('d', 10.0, lock=True) # [input]
            right_gripper_squeeze_in = Value('d', 0.0, lock=True)  # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            ee_ctrl = Brainco_Controller_ctrl(left_gripper_trigger_in, left_gripper_squeeze_in, right_gripper_trigger_in, right_gripper_squeeze_in,
                                                dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        else:
            pass
        
        # affinity mode (if you dont know what it is, then you probably don't need it)
        if args.affinity:
            import psutil
            p = psutil.Process(os.getpid())
            p.cpu_affinity([0,1,2,3]) # Set CPU affinity to cores 0-3
            try:
                p.nice(-20)           # Set highest priority
                logger_mp.info("Set high priority successfully.")
            except psutil.AccessDenied:
                logger_mp.warning("Failed to set high priority. Please run as root.")
                
            for child in p.children(recursive=True):
                try:
                    logger_mp.info(f"Child process {child.pid} name: {child.name()}")
                    child.cpu_affinity([5,6])
                    child.nice(-20)
                except psutil.AccessDenied:
                    pass

        # The seated session uses simulator scene state only while recording.
        if args.sim and (not args.h1_seated or args.record):
            reset_pose_publisher = ChannelPublisher("rt/reset_pose/cmd", String_)
            reset_pose_publisher.Init()
            from teleop.utils.sim_state_topic import start_sim_state_subscribe
            sim_state_subscriber = start_sim_state_subscribe()

        # record + headless / non-headless mode
        if args.record:
            image_height, image_width = head_camera_config["image_shape"][:2]
            recorder = EpisodeWriter(task_dir = os.path.join(args.task_dir, args.task_name),
                                     task_goal = args.task_goal,
                                     task_desc = args.task_desc,
                                     task_steps = args.task_steps,
                                     frequency = args.frequency,
                                     image_size=[image_width // (2 if head_camera_config["binocular"] else 1), image_height],
                                     rerun_log = not args.headless)

        logger_mp.info("----------------------------------------------------------------")
        logger_mp.info("🟢  Press [r] to start syncing the robot with your movements.")
        if args.record:
            logger_mp.info("🟡  Press [s] to START or SAVE recording (toggle cycle).")
        else:
            logger_mp.info("🔵  Recording is DISABLED (run with --record to enable).")
        logger_mp.info("🔴  Press [q] to stop and exit the program.")
        logger_mp.info("⚠️  IMPORTANT: Please keep your distance and stay safe.")
        glove_samples = {}
        glove_received_at = {}
        READY = True                  # now ready to (1) enter START state
        while not START and not STOP: # wait for start or stop signal.
            if args.h1_seated or defer_g1_23_start or args.quest_timeout is not None:
                check_control_workers(arm_ctrl, ee_ctrl if args.ee == "inspire_dfx" else None,
                                      require_arm_publisher=False)
            elif not args.sim and args.arm in ("G1_23", "G1_29", "H1", "H1_2"):
                check_control_workers(arm_ctrl, ee_ctrl if args.ee == "inspire_dfx" else None)
            if glove_socket is not None:
                from teleop.utils.vrtrix_glove import update_glove_inputs
                glove_samples, glove_received_at = update_glove_inputs(
                    glove_socket, glove_samples, glove_received_at,
                    (left_hand_pos_array, right_hand_pos_array),
                    glove_finger_valid, glove_updated_at, args.disable_right_ring,
                )
            time.sleep(0.033)
            if camera_config['head_camera']['enable_zmq'] and xr_need_local_img:
                head_img = img_client.get_head_frame()
                if head_img.bgr is not None:
                    tv_wrapper.render_to_xr(head_img.bgr)

        if args.h1_seated and not STOP:
            if not args.sim:
                require_h1_low_level_mode()
            if not STOP:
                check_control_workers(arm_ctrl, ee_ctrl, require_arm_publisher=False)
                arm_ctrl.activate_seated(h1_seated_tracking_deadline(tv_wrapper.get_tele_data()))

        logger_mp.info("---------------------🚀start Tracking🚀-------------------------")
        if arm_ctrl is not None and arm_ctrl.publish_thread is not None and not STOP:
            arm_ctrl.speed_gradual_max()

        head_img = None
        left_wrist_img = None
        right_wrist_img = None
        last_sol_q = None

        # main loop. robot start to follow VR user's motion
        while not STOP:
            if args.h1_seated or args.quest_timeout is not None or (not args.sim and args.arm in ("G1_23", "G1_29", "H1", "H1_2")):
                pending_g1_23_start = args.arm == "G1_23" and arm_ctrl is not None and arm_ctrl.publish_thread is None
                check_control_workers(arm_ctrl, ee_ctrl if args.ee == "inspire_dfx" else None,
                                      require_arm_publisher=not pending_g1_23_start)
            start_time = time.monotonic()
            # get image
            if camera_config['head_camera']['enable_zmq']:
                if args.record or xr_need_local_img:
                    head_img = img_client.get_head_frame()
                if xr_need_local_img and head_img.bgr is not None:
                    tv_wrapper.render_to_xr(head_img.bgr)
            if camera_config['left_wrist_camera']['enable_zmq']:
                if args.record:
                    left_wrist_img = img_client.get_left_wrist_frame()
            if camera_config['right_wrist_camera']['enable_zmq']:
                if args.record:
                    right_wrist_img = img_client.get_right_wrist_frame()

            # record mode
            if args.record and RECORD_TOGGLE:
                RECORD_TOGGLE = False
                if not RECORD_RUNNING:
                    if recorder.create_episode():
                        RECORD_RUNNING = True
                    else:
                        logger_mp.error("Failed to create episode. Recording not started.")
                else:
                    RECORD_RUNNING = False
                    recorder.save_episode()
                    if args.sim:
                        publish_reset_category(1, reset_pose_publisher)

            # get xr's tele data
            tele_data = tv_wrapper.get_tele_data()
            tracking_deadline = None
            if args.quest_timeout is not None:
                tracking_deadline = quest_tracking_deadline(tele_data, args.quest_timeout, time.monotonic())
                if tracking_deadline is None:
                    if arm_ctrl.publish_thread is not None:
                        arm_ctrl._stop_event.set()
                        raise RuntimeError("Quest tracking lost; stopping teleoperation.")
                    time.sleep(1 / args.frequency)
                    continue
            if (args.arm == "G1_23" and arm_ctrl is not None
                    and arm_ctrl.publish_thread is None and not STOP):
                if args.input_mode == "controller" and not controller_tracking_fresh(tele_data):
                    time.sleep(1 / args.frequency)
                    continue
                if not args.sim and not args.motion:
                    motion_switcher = MotionSwitcher()
                    status, result = motion_switcher.Enter_Debug_Mode()
                    debug_mode_was_entered = (
                        status == 0 and isinstance(result, dict) and result.get("name") == ""
                    )
                    if not debug_mode_was_entered:
                        raise RuntimeError(f"Enter debug mode failed (status={status}, result={result}).")
                    # The mode RPC can outlast the frame that triggered activation.
                    tele_data = tv_wrapper.get_tele_data()
                    if args.quest_timeout is not None:
                        tracking_deadline = quest_tracking_deadline(tele_data, args.quest_timeout, time.monotonic())
                        if tracking_deadline is None:
                            raise RuntimeError("Quest tracking lost during the G1 mode switch.")
                if not STOP:
                    arm_ctrl.speed_gradual_max()
                    arm_ctrl.start(tracking_deadline=tracking_deadline)
            if STOP:
                break
            if args.h1_seated:
                tracking_deadline = h1_seated_tracking_deadline(tele_data)
            if glove_socket is not None:
                from teleop.utils.vrtrix_glove import update_glove_inputs
                glove_samples, glove_received_at = update_glove_inputs(
                    glove_socket, glove_samples, glove_received_at,
                    (left_hand_pos_array, right_hand_pos_array),
                    glove_finger_valid, glove_updated_at, args.disable_right_ring,
                )
                with glove_authorized.get_lock():
                    glove_authorized.value = bool(START and not STOP)
            hand_tracking_valid = True
            if args.ee in ("dex3", "inspire_ftp", "inspire_dfx", "brainco") and hand_tracking_input:
                left_hand = np.asarray(tele_data.left_hand_pos, dtype=np.float64)
                right_hand = np.asarray(tele_data.right_hand_pos, dtype=np.float64)
                if args.ee == "inspire_dfx":
                    hand_updated_at = tele_data.hand_data_updated_at
                    hand_tracking_valid = (
                        left_hand.shape == (25, 3) and right_hand.shape == (25, 3)
                        and np.isfinite(left_hand).all() and np.isfinite(right_hand).all()
                        and hand_updated_at is not None and hand_updated_at > 0.0
                        and 0.0 <= time.monotonic() - hand_updated_at < 0.5
                    )
                if hand_tracking_valid:
                    with left_hand_pos_array.get_lock():
                        left_hand_pos_array[:] = left_hand.flatten()
                    with right_hand_pos_array.get_lock():
                        right_hand_pos_array[:] = right_hand.flatten()
            elif args.ee == "brainco" and args.input_mode == "controller":
                with left_gripper_trigger_in.get_lock():
                    left_gripper_trigger_in.value = tele_data.left_ctrl_triggerValue
                with left_gripper_squeeze_in.get_lock():
                    left_gripper_squeeze_in.value = tele_data.left_ctrl_squeezeValue
                with right_gripper_trigger_in.get_lock():
                    right_gripper_trigger_in.value = tele_data.right_ctrl_triggerValue
                with right_gripper_squeeze_in.get_lock():
                    right_gripper_squeeze_in.value = tele_data.right_ctrl_squeezeValue
            elif args.ee == "dex3" and args.input_mode == "controller":
                with left_dex3_trigger_value.get_lock():
                    left_dex3_trigger_value.value = tele_data.left_ctrl_triggerValue
                with right_dex3_trigger_value.get_lock():
                    right_dex3_trigger_value.value = tele_data.right_ctrl_triggerValue
            elif args.ee == "dex1" and args.input_mode == "controller":
                with left_gripper_value.get_lock():
                    left_gripper_value.value = tele_data.left_ctrl_triggerValue
                with right_gripper_value.get_lock():
                    right_gripper_value.value = tele_data.right_ctrl_triggerValue
            elif args.ee == "dex1" and hand_tracking_input:
                with left_gripper_value.get_lock():
                    left_gripper_value.value = tele_data.left_hand_pinchValue
                with right_gripper_value.get_lock():
                    right_gripper_value.value = tele_data.right_hand_pinchValue
            else:
                pass
            with xr_motion_data_ready.get_lock():
                xr_motion_data_ready.value = bool(tele_data.motion_data_ready) and hand_tracking_valid
            
            # high level control
            if duet_sim:
                fill_duet_wireless_controller(duet_wireless_message, tele_data)
                duet_wireless_publisher.Write(duet_wireless_message)
            elif controller_locomotion:
                if apply_controller_locomotion(tele_data, loco_wrapper):
                    START = False
                    STOP = True
                    EXIT_REASON = "controller_exit"
                    break

            # get current robot state data.
            if arm_ctrl is not None and args.arm == "G1_23":
                current_lr_arm_q, current_lr_arm_dq = arm_ctrl.get_current_dual_arm_state()
            else:
                current_lr_arm_q = arm_ctrl.get_current_dual_arm_q() if arm_ctrl is not None else np.array([])
                current_lr_arm_dq = arm_ctrl.get_current_dual_arm_dq() if arm_ctrl is not None else np.array([])

            # solve ik using motor data and wrist pose, then use ik results to control arms.
            time_ik_start = time.time()
            if arm_ctrl is not None:
                sol_q, sol_tauff, last_sol_q = resolve_arm_ik_target(
                tracking_ok=(
                    True if args.h1_seated or tracking_deadline is not None
                    else xr_tracking_ok(
                        tele_data.left_wrist_pose,
                        tele_data.right_wrist_pose,
                        tele_data.body_data_updated_at,
                        time.monotonic(),
                        0.5,
                    )
                    if body_tracking_input
                    else controller_tracking_fresh(tele_data)
                    if args.input_mode == "controller"
                    else (
                        xr_tracking_ok(
                            tele_data.left_wrist_pose,
                            tele_data.right_wrist_pose,
                            tele_data.hand_data_updated_at,
                            time.monotonic(),
                            0.5,
                        )
                    )
                ),
                left_wrist_pose=tele_data.left_wrist_pose,
                right_wrist_pose=tele_data.right_wrist_pose,
                current_lr_arm_q=current_lr_arm_q,
                current_lr_arm_dq=current_lr_arm_dq,
                arm_ik=arm_ik,
                last_sol_q=last_sol_q,
                tracking_fallback="hold",
                frequency=args.frequency,
                )
                if not np.isfinite(np.asarray(sol_q, dtype=np.float64)).all() or not np.isfinite(np.asarray(sol_tauff, dtype=np.float64)).all():
                    raise RuntimeError("IK returned a non-finite arm command; stopping teleoperation.")
                if STOP:
                    break
                if args.h1_seated or args.arm == "G1_23":
                    arm_ctrl.ctrl_dual_arm(sol_q, sol_tauff, tracking_deadline=tracking_deadline)
                else:
                    arm_ctrl.ctrl_dual_arm(sol_q, sol_tauff)
            else:
                sol_q, sol_tauff = np.array([]), np.array([])
            time_ik_end = time.time()
            logger_mp.debug(f"ik:\t{round(time_ik_end - time_ik_start, 6)}")

            # record data
            if args.record:
                READY = recorder.is_ready() # now ready to (2) enter RECORD_RUNNING state
                # dex hand or gripper
                if args.ee == "dex3" and hand_tracking_input:
                    with dual_hand_data_lock:
                        left_ee_state = dual_hand_state_array[:7]
                        right_ee_state = dual_hand_state_array[-7:]
                        left_hand_action = dual_hand_action_array[:7]
                        right_hand_action = dual_hand_action_array[-7:]
                        current_body_state = []
                        current_body_action = []
                elif args.ee == "dex1" and hand_tracking_input:
                    with dual_gripper_data_lock:
                        left_ee_state = [dual_gripper_state_array[0]]
                        right_ee_state = [dual_gripper_state_array[1]]
                        left_hand_action = [dual_gripper_action_array[0]]
                        right_hand_action = [dual_gripper_action_array[1]]
                        current_body_state = []
                        current_body_action = []
                elif args.ee == "dex1" and args.input_mode == "controller":
                    with dual_gripper_data_lock:
                        left_ee_state = [dual_gripper_state_array[0]]
                        right_ee_state = [dual_gripper_state_array[1]]
                        left_hand_action = [dual_gripper_action_array[0]]
                        right_hand_action = [dual_gripper_action_array[1]]
                        current_body_state = arm_ctrl.get_current_motor_q().tolist()
                        current_body_action = list(controller_velocity(tele_data))
                elif (args.ee in ("inspire_dfx", "inspire_ftp", "brainco") and hand_tracking_input) or (args.ee == "inspire_dfx" and args.glove_port is not None):
                    with dual_hand_data_lock:
                        left_ee_state = dual_hand_state_array[:6]
                        right_ee_state = dual_hand_state_array[-6:]
                        left_hand_action = dual_hand_action_array[:6]
                        right_hand_action = dual_hand_action_array[-6:]
                        current_body_state = []
                        current_body_action = []
                elif (args.ee == "brainco" and args.input_mode == "controller"):
                    with dual_hand_data_lock:
                        left_ee_state = dual_hand_state_array[:6]
                        right_ee_state = dual_hand_state_array[-6:]
                        left_hand_action = dual_hand_action_array[:6]
                        right_hand_action = dual_hand_action_array[-6:]
                        current_body_state = arm_ctrl.get_current_motor_q().tolist()
                        current_body_action = list(controller_velocity(tele_data))
                else:
                    left_ee_state = []
                    right_ee_state = []
                    left_hand_action = []
                    right_hand_action = []
                    current_body_state = []
                    current_body_action = []

                # arm state and action
                arm_dof = len(current_lr_arm_q) // 2
                left_arm_state  = current_lr_arm_q[:arm_dof]
                right_arm_state = current_lr_arm_q[arm_dof:]
                left_arm_action = sol_q[:arm_dof]
                right_arm_action = sol_q[arm_dof:]
                if RECORD_RUNNING:
                    colors = record_color_frames(head_camera_config["binocular"], head_img,
                                                 left_wrist_img, right_wrist_img)
                    depths = {}
                    states = {
                        "left_arm": {                                                                    
                            "qpos":   left_arm_state.tolist(),    # numpy.array -> list
                            "qvel":   [],                          
                            "torque": [],                        
                        }, 
                        "right_arm": {                                                                    
                            "qpos":   right_arm_state.tolist(),       
                            "qvel":   [],                          
                            "torque": [],                         
                        },                        
                        "left_ee": {                                                                    
                            "qpos":   left_ee_state,           
                            "qvel":   [],                           
                            "torque": [],                          
                        }, 
                        "right_ee": {                                                                    
                            "qpos":   right_ee_state,       
                            "qvel":   [],                           
                            "torque": [],  
                        }, 
                        "body": {
                            "qpos": current_body_state,
                        }, 
                    }
                    actions = {
                        "left_arm": {                                   
                            "qpos":   left_arm_action.tolist(),       
                            "qvel":   [],       
                            "torque": [],      
                        }, 
                        "right_arm": {                                   
                            "qpos":   right_arm_action.tolist(),       
                            "qvel":   [],       
                            "torque": [],       
                        },                         
                        "left_ee": {                                   
                            "qpos":   left_hand_action,       
                            "qvel":   [],       
                            "torque": [],       
                        }, 
                        "right_ee": {                                   
                            "qpos":   right_hand_action,       
                            "qvel":   [],       
                            "torque": [], 
                        }, 
                        "body": {
                            "qpos": current_body_action,
                        }, 
                    }
                    if args.sim:
                        sim_state = sim_state_subscriber.read_data()            
                        recorder.add_item(colors=colors, depths=depths, states=states, actions=actions, sim_state=sim_state)
                    else:
                        recorder.add_item(colors=colors, depths=depths, states=states, actions=actions)

            current_time = time.monotonic()
            time_elapsed = current_time - start_time
            sleep_time = max(0, (1 / args.frequency) - time_elapsed)
            time.sleep(sleep_time)
            logger_mp.debug(f"main process sleep: {sleep_time}")

    except KeyboardInterrupt:
        EXIT_REASON = "keyboard_interrupt"
        logger_mp.info("⛔ KeyboardInterrupt, exiting program...")
    except Exception:
        EXIT_REASON = "exception"
        import traceback
        logger_mp.error(traceback.format_exc())
    finally:
        STOP = True
        seated = getattr(args, "h1_seated", False)
        if seated and arm_ctrl is not None:
            arm_ctrl._stop_event.set()
        if ee_ctrl is not None and getattr(args, "ee", None) == "inspire_dfx":
            ee_ctrl._stop_event.set()
        if duet_wireless_publisher is not None:
            duet_wireless_message.lx = 0.0
            duet_wireless_message.ly = 0.0
            duet_wireless_message.rx = 0.0
            duet_wireless_message.keys = 0
            duet_wireless_publisher.Write(duet_wireless_message)
        locomotion_stopped = loco_wrapper is None
        try:
            if loco_wrapper is not None:
                locomotion_stopped = loco_wrapper.stop_motion()
        except Exception as e:
            locomotion_stopped = False
            logger_mp.error(
                f"Failed to confirm zero locomotion command: {e}. Use the physical E-stop."
            )

        arm_stopped = arm_ctrl is None
        try:
            if (arm_ctrl is not None and not seated and arm_ctrl.publish_thread is not None
                    and not arm_ctrl._stop_event.is_set()):
                return_home = (
                    args.return_arms_home_on_exit
                    and EXIT_REASON in ("keyboard_quit", "controller_exit")
                    and locomotion_stopped
                    and not arm_ctrl._stop_event.is_set()
                    and (args.sim or arm_ctrl.hold_current_position())
                )
                if return_home:
                    arm_ctrl.ctrl_dual_arm_go_home()
                elif arm_ctrl.hold_current_position():
                    # Let the 250 Hz publisher send the measured hold target before it stops.
                    time.sleep(max(0.02, 3.0 * getattr(arm_ctrl, "control_dt", 0.01)))
                else:
                    logger_mp.error("Arm hold was not confirmed; stopping arm publisher without homing.")
        except Exception as e:
            logger_mp.error(f"Failed to set arm shutdown target: {e}")

        try:
            if arm_ctrl is not None:
                arm_stopped = arm_ctrl.stop()
                if not arm_stopped:
                    logger_mp.error("Failed to stop arm controller threads.")
        except Exception as e:
            arm_stopped = False
            logger_mp.error(f"Failed to stop arm controller: {e}")

        try:
            stop_ee = getattr(ee_ctrl, "stop", None)
            if stop_ee is not None and not stop_ee():
                logger_mp.error("Failed to stop end-effector controller.")
        except Exception as e:
            logger_mp.error(f"Failed to stop end-effector controller: {e}")

        if locals().get("glove_socket") is not None:
            try:
                glove_socket.close()
            except Exception as e:
                logger_mp.error(f"Failed to close VRTRIX glove socket: {e}")

        try:
            _restore_g1_mode(
                motion_switcher,
                args.arm,
                args.motion,
                args.sim,
                debug_mode_was_entered or getattr(motion_switcher, "debug_mode_released", False) is True,
                arm_stopped,
            )
        except Exception as e:
            logger_mp.error(f"Failed to restore G1 mode: {e}")

        try:
            if loco_wrapper is not None and not loco_wrapper.close():
                logger_mp.error("Locomotion RPC worker did not stop within its bounded timeout.")
        except Exception as e:
            logger_mp.error(f"Failed to stop locomotion RPC worker: {e}")
        
        try:
            if ipc_server is not None:
                ipc_server.stop()
            elif listen_keyboard_thread is not None:
                stop_listening()
                listen_keyboard_thread.join(timeout=1.0)
                if listen_keyboard_thread.is_alive():
                    logger_mp.error("Keyboard listener thread did not stop within 1.0s.")
        except Exception as e:
            logger_mp.error(f"Failed to stop keyboard listener or ipc server: {e}")
        
        try:
            if img_client is not None:
                img_client.close()
        except Exception as e:
            logger_mp.error(f"Failed to close image client: {e}")

        try:
            if tv_wrapper is not None:
                tv_wrapper.close()
        except Exception as e:
            logger_mp.error(f"Failed to close televuer wrapper: {e}")

        try:
            if remote_monitor is not None:
                remote_monitor.close()
        except Exception as e:
            logger_mp.error(f"Failed to close Unitree remote monitor: {e}")

        try:
            if locals().get("reset_pose_publisher") is not None:
                reset_pose_publisher.Close()
        except Exception as e:
            logger_mp.error(f"Failed to close sim reset publisher: {e}")

        try:
            if sim_state_subscriber is not None:
                sim_state_subscriber.stop_subscribe()
        except Exception as e:
            logger_mp.error(f"Failed to stop sim state subscriber: {e}")
        
        try:
            if recorder is not None:
                recorder.close()
        except Exception as e:
            EXIT_REASON = "exception"
            logger_mp.error(f"Failed to close recorder: {e}")
        logger_mp.info("✅ Finally, exiting program.")
        exit(1 if EXIT_REASON == "exception" else 0)
