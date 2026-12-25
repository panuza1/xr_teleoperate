# XR Teleoperate

> Full original documentation: [README_old.md](README_old.md)

Quest hand or controller tracking controls the Unitree G1 arms. Locomotion input is selectable with `--locomotion-input` (`quest` by default):

- Left stick vertical: forward/backward
- Left stick horizontal: strafe left/right
- Right stick horizontal: yaw left/right
- Right stick vertical: ignored

- `quest`: Quest thumbsticks command high-level locomotion.
- `unitree`: the native Unitree wireless controller remains responsible for locomotion; xr_teleoperate only monitors `rt/lowstate`.
- `none`: xr_teleoperate sends no locomotion commands.

The Unitree wireless remote monitor is read-only. This project does not directly command low-level leg joints in motion mode.

## Safety

Before using a physical G1:

- Put the robot in **Regular Mode**, not Running Mode.
- Use a stand or gantry for the first test.
- Keep the physical e-stop ready and use a second person as a spotter.
- Test Quest input with the no-DDS inspector before enabling walking.
- On shutdown, the program requests an acknowledged zero-velocity Loco command before handling the arms. If zero velocity cannot be acknowledged, use the physical e-stop.
- `LocoClient.Damp()` requests a locomotion mode. Use the physical emergency stop in an emergency. To return the arms home on `q` or controller exit, pass `--return-arms-home-on-exit`. Homing requires fresh arm feedback and an acknowledged locomotion stop when Quest controls walking.

## Installation

Tested with Ubuntu 20.04/22.04 and Python 3.10.

### 1. Clone the repository

```bash
source ~/miniconda3/etc/profile.d/conda.sh

cd ~/Documents/fibo/project_humanoid
git clone https://github.com/unitreerobotics/xr_teleoperate.git
cd xr_teleoperate
git submodule update --init --depth 1
```

Skip the clone command if the repository already exists.

### 2. Install the teleoperation environment

```bash
conda create -n tv python=3.10 pinocchio=3.1.0 numpy=1.26.4 -c conda-forge
conda activate tv

cd ~/Documents/fibo/project_humanoid/xr_teleoperate
pip install -r requirements.txt
pip install -e teleop/teleimager --no-deps
pip install -e teleop/televuer
```

On Jetson and other ARM64 hosts, use the Conda environment's Pinocchio build with
CasADi bindings. If a user-site pip install shadows it, launch with
`PYTHONNOUSERSITE=1` after installing the teleop dependencies into the environment.

Install Unitree SDK2:

```bash
cd ~/Documents/fibo/project_humanoid
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd unitree_sdk2_python
pip install -e .
```

Use Unitree SDK2 commit `404fe44` or newer.

### 3. Install the image-server environment

```bash
cd ~
git clone https://github.com/unitreerobotics/xr_teleoperate.git
cd ~/xr_teleoperate
git submodule update --init --depth 1

conda create -n teleimager python=3.10
conda activate teleimager

cd ~/xr_teleoperate/teleop/teleimager
pip install -e ".[server]"
```

Skip the clone command if `~/xr_teleoperate` already exists on the image-server computer.

### 4. Create the Quest HTTPS certificate

```bash
conda activate tv
cd ~/Documents/fibo/project_humanoid/xr_teleoperate/teleop/televuer

openssl req -x509 -nodes -days 365 -newkey rsa:2048 \
  -keyout key.pem -out cert.pem

mkdir -p ~/.config/xr_teleoperate
cp cert.pem key.pem ~/.config/xr_teleoperate/
sudo ufw allow 8012
```

## Simulation

### G1_23 arms in MuJoCo

This runs the checked-in `scene_23dof.xml` with a fixed base and the existing G1_23 arm IK/controller. Arm commands and state use `rt/lowcmd` and `rt/lowstate` on DDS domain 1 and interface `lo`; teleop is explicitly in `--sim` mode. Quest passthrough uses the headset cameras, so no image server is needed.

First, in a separate terminal, check the headset event streams without DDS or robot commands:

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate tv
cd ~/Documents/fibo/project_humanoid/g1_inspire_workspace/xr_teleoperate
python teleop/inspect_hybrid_input.py --input-mode body-controller --locomotion-input quest
```

Enable Quest Browser's WebXR Experiments flag, then open `https://<HOST_IP>:8012` and enter VR. Hold both Touch Controllers, move both arms, and operate both sticks. `BODY TRACKING`, `LEFT CONTROLLER`, and `RIGHT CONTROLLER` must remain active while the six shoulder/elbow/wrist values and joystick values update. This check requires the headset.

Then use these two terminals:

Terminal 1 — G1_23 MuJoCo simulation:

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree
cd ~/Documents/fibo/project_humanoid/unitree_mujoco/simulate_python
python g1_23_arm_sim.py
```

Terminal 2 — Quest body wrists to both arms:

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate tv
cd ~/Documents/fibo/project_humanoid/g1_inspire_workspace/xr_teleoperate/teleop
python teleop_hand_and_arm.py \
  --arm G1_23 \
  --input-mode body-controller \
  --display-mode pass-through \
  --locomotion-input none \
  --sim
```

Press `r` to start arm tracking and `q` to exit. `BODY_MOVE` wrist poses drive the existing G1_23 IK; controller poses are ignored and controller sticks remain available. Stale body data holds the last arm target, while stale controller data produces zero velocity. The simulation is arms-only and fixed-base because this local MuJoCo repository has no compatible G1_23 walking policy. Do not add `--motion`; MuJoCo does not implement the physical G1 `LocoClient`.

### Existing Isaac Lab simulation

Install [unitree_sim_isaaclab](https://github.com/unitreerobotics/unitree_sim_isaaclab) and its `unitree_sim_env` environment by following that repository’s installation instructions.

### Terminal 1 — Start the simulator

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env
cd ~/unitree_sim_isaaclab

python sim_main.py \
  --device cpu \
  --enable_cameras \
  --task Isaac-PickPlace-Cylinder-G129-Dex3-Joint \
  --enable_dex3_dds \
  --robot_type g129
```

Click once inside the simulator window after it opens.

### Terminal 2 — Start XR teleoperation

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate tv
cd ~/Documents/fibo/project_humanoid/g1_inspire_workspace/xr_teleoperate/teleop

python teleop_hand_and_arm.py \
  --arm G1_29 \
  --ee dex3 \
  --input-mode hand \
  --sim
```

The existing simulator does not implement the G1 `LocoClient` sport API, so this simulation command does not verify controller walking.

## Physical G1

Use two terminals. Keep Terminal 1 running while teleoperation runs in Terminal 2.

### Terminal 1 — Start the RealSense image server

```bash
source ~/miniconda3/etc/profile.d/conda.sh

conda activate teleimager
cd ~/xr_teleoperate/teleop/teleimager
sudo systemctl stop realsense_gst.service
python -m teleimager.image_server
```

### Terminal 2 — Arms only

This mode uses Quest hand tracking for the arms and does not enable controller walking.

```bash
source ~/miniconda3/etc/profile.d/conda.sh

conda activate tv
cd ~/Documents/fibo/project_humanoid/g1_inspire_workspace/xr_teleoperate/teleop
python teleop_hand_and_arm.py \
  --arm G1_29 \
  --input-mode hand \
  --img-server-ip 192.168.123.164 \
  --image-transport zmq
```

### Terminal 2 — G1_23 controller-tracked arms + controller walking

This is the official Unitree controller flow: Touch Plus 6DoF poses drive the existing arm IK while the same controllers provide locomotion input. Do not pass `--ee` for a standard G1_23 without dexterous hands.

```bash
source ~/miniconda3/etc/profile.d/conda.sh

conda activate tv
cd ~/Documents/fibo/project_humanoid/g1_inspire_workspace/xr_teleoperate/teleop
python teleop_hand_and_arm.py \
  --arm G1_23 \
  --input-mode controller \
  --motion \
  --locomotion-input quest \
  --img-server-ip 192.168.123.164 \
  --image-transport zmq
```

Physical G1_23 arm commands begin after `r`. For Quest controllers with VRTRIX
and Inspire DFX, use `--motion --locomotion-input none` when the native G1
motion service should keep control of the legs. Without `--motion`, the
low-level controller holds the measured leg and waist positions. A stationary
G1_23 glove session uses a 0.5 s Quest and arm-target watchdog by default.
`--quest-timeout` can set a different timeout up to 1 second. Restart the
session after a watchdog stop.

### Terminal 2 — Hand-tracked arms + Unitree controller walking

Quest hand tracking still drives the arms and Inspire DFX hands. Quest controller locomotion is disabled, and the native Unitree motion system owns the legs:

```bash
python teleop_hand_and_arm.py \
  --arm G1_29 \
  --input-mode hand \
  --motion \
  --locomotion-input unitree \
  --ee inspire_dfx \
  --img-server-ip 192.168.123.164 \
  --image-transport zmq
```

```text
Quest 3 hand tracking -> IK -> rt/arm_sdk -> G1 arms
Quest 3 hand tracking -> Inspire DFX hands

Unitree wireless controller -> native G1 motion system -> G1 legs
```

Current maximum command scales:

- Translation: `0.30`
- Yaw: `0.30`
- Controller timeout: `0.5 s`
- Loco RPC timeout: `0.1 s` by default; configurable from `0.01` to `0.5` seconds with `--locomotion-rpc-timeout`. RPC work runs on a single bounded worker so the IK/control loop does not wait for acknowledgements.

The left controller pose drives the left wrist target and the right controller pose drives the right wrist target. Right **A** exits teleoperation. Pressing both thumbsticks requests damping mode. If either controller pose becomes stale, the arms hold their last IK target; stale joystick axes command zero velocity.

## Quest connection

1. Put the Quest and host computer on the same network.
2. Open `https://<HOST_IP>:8012` in the Quest browser.
3. Accept the certificate warning and select **Virtual Reality**.
4. Allow hand/controller permissions.
5. Align both controllers with the robot’s initial arm pose.
6. Press **r** in the teleoperation terminal to start.
7. Press **q** to quit.

## Safe Quest-only input test

This command starts no DDS client and sends nothing to the G1:

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate tv
cd ~/Documents/fibo/project_humanoid/g1_inspire_workspace/xr_teleoperate

python teleop/inspect_hybrid_input.py --input-mode controller --frequency 10
```

Move each controller separately and verify that only its corresponding `LEFT WRIST XYZ` or `RIGHT WRIST XYZ` value changes. Verify that both controllers and `ARM TRACKING` become active, the joysticks continue updating while the controllers move, centered sticks produce `Move(0, 0, 0)`, and stale input returns the affected axes to zero before running the physical motion-mode command.

To inspect the Unitree-owned or no-locomotion paths without DDS or robot commands:

```bash
python teleop/inspect_hybrid_input.py --locomotion-input unitree --duration 10
python teleop/inspect_hybrid_input.py --locomotion-input none --duration 10
```

## XR Teleop Web UI

From the repository root, start the local UI and open
`http://127.0.0.1:8080`:

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate tv
python web_ui.py
```

The `light | b&w | dark` selector and last configuration are stored in browser
localStorage. The generated command is the exact argument list used by
`start`; `stop` sends the managed teleop process through its existing cleanup
path. The resizable xterm.js diagnostics terminal receives the process PTY over
a WebSocket, preserves ANSI/Unicode output, shows its exit status, and forwards
keys only while that terminal has focus. This lets the existing CLI handle
runtime keys such as `r` and `q` unchanged. Terminal output can be copied or
cleared without affecting the process.

The Basic, Advanced, and All Parameters views are generated from the real
`argparse` declarations in `teleop_hand_and_arm.py`. CLI choices, defaults, and
help text therefore stay aligned with the launcher. Every field remains
editable after applying a preset; modified values have field-level reset and
validation controls, and uncommon future flags can be appended through Extra
CLI Arguments.
# H1 / H1-2 fixed-base teleoperation simulation

The H1 and H1-2 MuJoCo + Inspire RH56 simulator is maintained in the companion
`panuza1/unitree_mujoco` repository on `feat/h1-teleop`. From a checkout of both
repositories, install CycloneDDS, Unitree SDK2 Python, and MuJoCo (the two
SDK repositories below are additional upstream dependencies):

```bash
cd ..
git clone --depth 1 --branch releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds.git
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd cyclonedds
mkdir -p build install
cd build
cmake .. -DCMAKE_INSTALL_PREFIX=../install
cmake --build . --target install -j"$(nproc)"
cd ../../unitree_sdk2_python
export CYCLONEDDS_HOME="$(realpath ../cyclonedds/install)"
python3 -m pip install -e .
python3 -m pip install mujoco
cd ../unitree_mujoco
python3 simulate_python/h1_inspire_sim.py --robot H1 --interface lo --domain 1
```

For H1-2, run this simulator command instead:

```bash
cd ../unitree_mujoco
python3 simulate_python/h1_inspire_sim.py --robot H1_2 --interface lo --domain 1
```

In another terminal, launch teleoperation from `xr_teleoperate/teleop` with
the corresponding model:

```bash
cd ../xr_teleoperate/teleop
PYTHONNOUSERSITE=1 python3 teleop_hand_and_arm.py --arm H1 --arm-reach-gain 1.2 --input-mode controller --display-mode pass-through --ee inspire_dfx --glove-port 5005 --locomotion-input none --sim --network-interface lo
```

For H1-2:

```bash
cd ../xr_teleoperate/teleop
PYTHONNOUSERSITE=1 python3 teleop_hand_and_arm.py --arm H1_2 --arm-reach-gain 1.2 --input-mode controller --display-mode pass-through --ee inspire_dfx --glove-port 5005 --locomotion-input none --sim --network-interface lo
```

Add `--disable-right-ring` to either teleoperation command for a faulty
right ring sensor. It ignores that value and commands the simulated finger
fully open; default five-finger tracking remains unchanged. Both glove packets
are received independently on port 5005. A partial right packet may omit
`ring` only when it includes `"disabled_fingers":["ring"]`. The Windows
VRTRIX sender checkout and proprietary SDK are not available in this workspace,
so `--hand both` and one-receiver dual acquisition are not verified.

The simulator and loopback DDS commands below were run headlessly. Numerical
H1/H1-2 IK/FK checks and teleop regressions pass in the `tv` Conda environment
with `PYTHONNOUSERSITE=1`. Physical Quest/glove acquisition is not available
in this workspace.

Run one fixed-base simulator step sequence without a viewer using
`python3 simulate_python/h1_inspire_sim.py --robot H1 --headless --steps 100`
(replace `H1` with `H1_2`). Simulation commands do not validate physical Quest
or glove hardware.

In this integrated mode, Quest controller 6DoF poses feed the selected H1/H1-2
arm IK and publish `rt/lowcmd`; they do not set hand targets. VRTRIX UDP input
on port 5005 independently updates the left and right Inspire hand targets and
publishes `rt/inspire/cmd`; it does not enter arm IK. A stale hand retains its
last target while a fresh hand continues. Locomotion is disabled. Both
processes use DDS domain 1 on loopback, and the simulator remains fixed-base.
The hand worker waits for a fresh `rt/inspire/state` sample before it starts
publishing and stops if feedback becomes stale or any motor reports `lost`.

Run the headless model and loopback DDS regressions from `unitree_mujoco`:

```bash
PYTHONPATH=../unitree_sdk2_python python3 -m unittest \
  simulate_python.test.test_h1_inspire_models \
  simulate_python.test.test_h1_inspire_dds -v
```

The DDS test starts both fixed-base models in turn, checks sustained
`rt/lowstate` and `rt/inspire/state` samples and zero Inspire lost counters,
drives an arm slot and hand slots, then keeps the production H1/H1-2 arm
controller alive through its freshness watchdog. Run the teleop unit checks
from `xr_teleoperate`:

```bash
PYTHONNOUSERSITE=1 python3 -m unittest \
  teleop.test_h1_readiness \
  teleop.robot_control.test_h1_arm_reach_gain \
  teleop.robot_control.test_inspire_sim_worker \
  teleop.utils.test_vrtrix_glove \
  teleop.utils.test_xr_tracking_fallback \
  teleop.televuer.tests.test_hybrid_input -v
```

## Real H1 / H1-2 hardware preparation

### Read-only preflight

Start from the repository root with the Python Unitree SDK2 dependencies
installed. This command creates subscribers only; it never publishes a
command or changes a robot mode. Domain 0 is the real-hardware default.

```bash
cd teleop
python3 tools/check_h1_hardware.py --robot H1 --interface enp3s0 --domain 0
python3 tools/check_h1_hardware.py --robot H1_2 --interface enp3s0 --domain 0
```

Replace `enp3s0` with the interface connected to the robot. The checker waits
at most 8 seconds for both `rt/lowstate` and `rt/inspire/state`, samples for 2
seconds, and reports message rate, freshness, motor counts, finite joint
positions/velocities, and Inspire `lost` counters. H1 uses the Go lowstate type
with 20 motor slots and arm DDS indices `(16,17,18,19,12,13,14,15)` (left arm
then right arm). H1-2 uses the HG type with 35 DDS slots, 27 active body motors,
and arm indices 13–26. Inspire uses Go `MotorStates_` / `MotorCmds_`, 12 slots,
and normalized q values in `[0,1]`; motor IDs 0–5 are right
`pinky, ring, middle, index, thumb bend, thumb rotation`, IDs 6–11 are left in
the same order. A body validation failure does not end hand discovery.
If `rt/inspire/state` is still missing after the discovery window, check that
the Inspire service is running, can open its serial device, and uses DDS
domain 0, the robot-facing network interface, and the `inspire` namespace.

### Inspire DFX service

Use the official
[Unitree DFX Inspire service](https://github.com/unitreerobotics/dfx_inspire_service),
not a second serial driver. Its README documents H1 and G1. It does not
explicitly confirm H1-2 support. The service uses one serial path at 115200 baud
in the source and addresses the right and left RH56 as Inspire IDs 1 and 2.
Confirm the actual H1 cable, serial device, baud, hand IDs, connector pinout, hand firmware, power source,
and mounting onsite; do not copy G1 electrical assumptions to H1. H1-2 hand
support stays blocked until Unitree confirms the service is compatible.

On the robot computer, install the official SDK2 C++ prerequisites first:

```bash
sudo apt install libboost-all-dev libspdlog-dev
git clone https://github.com/unitreerobotics/unitree_sdk2.git
cd unitree_sdk2
mkdir build && cd build
cmake ..
make -j6
sudo make install
```

Then build and start the official serial-to-DDS service:

```bash
git clone https://github.com/unitreerobotics/dfx_inspire_service.git
cd dfx_inspire_service
mkdir build && cd build
cmake ..
make -j6
sudo ./inspire_h1 -s /dev/ttyUSB0 --network enp3s0
```

Use the onsite-confirmed serial device in place of `/dev/ttyUSB0`. Keep the
service terminal running. The service command can access serial hardware and
starts the hand serial-to-DDS service; it does not command a hand pose by
itself. Do not run any sample publisher during preflight.

### Commands that can move physical hardware

Live teleoperation is disabled unless `--authorize-hardware-movement` and a
matching `--confirm-hardware-mode H1` or `H1_2` are supplied. Those options are
an explicit operator gate, not a substitute for vendor instructions. Confirm
the correct low-level mode, recovery procedure, clear workspace, secured robot,
physical emergency stop, power limits, and spotter before using them. The SDK
examples and this checkout do not establish H1/H1-2 recovery requirements.

For physical H1 arm control, put the robot in Develop mode using the procedure
for its firmware and confirm the site's recovery procedure. The launcher
requires a successful motion-service query with an empty active mode. On H1,
startup and shutdown leave mode selection to the operator. [H1 user manual](https://marketing.unitree.com/article/en/H1/User_Manual.html), [Unitree H1 low-level SDK example](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/h1/low_level/humanoid.hpp)

Unitree's SDK uses `ReleaseMode()` to deactivate the high-level motion service.
That can interrupt remote actions that depend on this service. The H1 SDK's
`Damp()` method returns `None` by design, including on success, because it
discards the underlying status. A `[ClientStub] send request error` means DDS
could not send the RPC request. An inactive service can leave the writer
unmatched. Check the active service and DDS interface before diagnosing a
remote fault. [H1 locomotion client](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/h1/loco/h1_loco_client.py), [SDK DDS writer](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/core/channel.py)

Quest arm-only, after the onsite checks above:

```bash
cd teleop
python3 teleop_hand_and_arm.py --arm H1 --input-mode controller --display-mode pass-through --locomotion-input none --network-interface enp3s0 --authorize-hardware-movement --confirm-hardware-mode H1
```

For H1-2, substitute `--arm H1_2` and
`--confirm-hardware-mode H1_2`. Quest tracking is held at the last safe arm
target when stale; feedback loss stops arm command publication. A stopped DDS
publisher is not a physical emergency stop.

VRTRIX RH56 hand-only (H1 only; H1-2 DFX hardware compatibility is unconfirmed):

```bash
cd teleop
python3 teleop_hand_and_arm.py --arm H1 --hands-only --input-mode controller --display-mode pass-through --ee inspire_dfx --glove-port 5005 --enable-real-glove --locomotion-input none --network-interface enp3s0 --authorize-hardware-movement --confirm-hardware-mode H1
```

#### H1 seated upper-body control

Run the read-only H1 preflight first. It reports each out-of-range arm joint,
including its DDS slot, measured position, and violated limit. The reported
shoulder-yaw readings of −1.302941 and +1.310390 rad fail preflight and startup.
Confirm calibration with Unitree and obtain a passing preflight before
live activation. The software applies the published position limits to both
measured arm state and commanded targets. [Unitree H1 URDF](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/h1_description/urdf/h1_with_hand.urdf)

Use a physically supported seated H1 already in Unitree Develop mode. The
seated launcher checks for an inactive motion service when you press `r`.
Keep the robot in the vendor-approved mode throughout the session.

```bash
cd teleop
PYTHONNOUSERSITE=1 python3 teleop_hand_and_arm.py \
  --arm H1 --h1-seated --input-mode controller --display-mode pass-through \
  --ee inspire_dfx --glove-port 5005 --enable-real-glove --locomotion-input none \
  --network-interface enp3s0 --authorize-hardware-movement --confirm-hardware-mode H1
```

Use the robot-facing interface in place of `enp3s0`. On Windows, configure
the deployed VRTRIX sender to send per-hand normalized JSON to the Ubuntu
host on UDP port 5005. When running with a disabled right ring sensor, use
`--disable-right-ring` with the sender configured to omit the faulty reading.
Only one receiver can bind the UDP port. Confirm this is the only teleop
process publishing commands to the robot's DDS domain.

Press `r` with both Quest controllers tracking. The arm publisher starts
from the latest valid measured pose and controls eight arm joints. Other
slots use the H1 SDK's position and velocity stop values with zero gains and
zero torque. Locomotion is disabled. Hand commands require fresh valid glove
input and hand feedback. The seated session exits on invalid tracking or
once either Quest controller loses freshness for 0.5 seconds. Arm feedback
loss also stops publication. After either fault, restore the inputs and
relaunch before pressing `r` again. Press `q` to stop both publishers without
homing. Verify the firmware's response to passive lower-body fields, loss of
commands, and operator recovery during the supported onsite test. The official
Inspire service may repeat its last command for up to one second after
publication ends. [Inspire subscription timeout](https://github.com/unitreerobotics/dfx_inspire_service/blob/master/include/dds/Subscription.h)

For non-seated combined control, use the hand-only command without
`--hands-only`. That path begins arm position hold during initialization.
Glove packets carry a hand identifier and normalized bends. A fresh hand can
continue when the other glove is stale.

For recording, add these options to either live command:

```text
--record --task-dir ./utils/data --task-name h1_trial --task-goal "H1 teleoperation" --task-desc "onsite validation" --task-steps "arm and hand test"
```

Press `s` to start/save an episode, `q` for normal shutdown. Normal shutdown
holds the latest measured arm position and stops software workers; homing is
off by default. `--return-arms-home-on-exit` explicitly requests a return to
zero and should only be used after confirming physical clearance. In an
emergency, use the robot's physical emergency stop and onsite procedure
immediately; do not rely on stopping DDS publication or closing this program.

The command `python3 tools/check_h1_hardware.py ...` above is read-only. The
DFX service launch opens the hand serial connection. Commands containing
`teleop_hand_and_arm.py` can move hardware only with explicit authorization
flags and after pressing `r`.

Run the H1/H1-2 recording, VRTRIX freshness/mapping, tracking fallback, and
G1 lifecycle regressions from the `xr_teleoperate` root:

```bash
python3 -m unittest teleop.test_h1_preflight teleop.test_h1_readiness teleop.test_h1_recording teleop.utils.test_vrtrix_glove teleop.utils.test_xr_tracking_fallback teleop.robot_control.test_inspire_sim_worker teleop.robot_control.test_arm_controller_shutdown teleop.robot_control.test_arm_only_message_equivalence teleop.robot_control.test_h1_safety_gates teleop.test_controller_locomotion
```
