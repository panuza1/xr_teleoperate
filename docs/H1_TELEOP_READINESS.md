# H1 / H1-2 integrated MuJoCo teleoperation

This checkout uses `feat/h1-teleop`. The companion simulator is
`unitree_mujoco` on `feat/h1-teleop`. Both variants run fixed-base, in
simulation only, on DDS domain 1 and interface `lo`.

## Input and DDS mapping

- Quest controller 6DoF wrist poses go to H1/H1-2 arm IK and the body
  `rt/lowcmd` stream. Quest controller poses do not set Inspire hand targets.
- VRTRIX UDP packets on port 5005 update left and right Inspire targets
  independently. A stale glove holds only its own last target while a fresh
  glove can continue. The controller publishes both hands on
  `rt/inspire/cmd`; Quest tracking remains arm-only.
- `--disable-right-ring` ignores the right ring value even in a legacy
  five-finger packet and keeps the simulated right ring fully open. A sender
  may omit that value only when it marks `disabled_fingers: ["ring"]`.
- H1 body state uses Unitree Go lowstate with 20 slots. Left arm slots are
  16–19 and right arm slots are 12–15.
- H1-2 body state uses Unitree HG lowstate with 35 slots. The 27 active joints
  are in slots 0–26; left arm slots are 13–19 and right arm slots are 20–26.
- Inspire state and command use Unitree Go `MotorStates_` / `MotorCmds_` with
  12 slots. IDs 0–5 are right pinky, ring, middle, index, thumb bend and thumb
  rotation; IDs 6–11 are the left hand in the same order. Simulation reports
  zero `lost` values. The worker waits for fresh feedback before its first
  command and stops on stale feedback or any nonzero lost counter.

## Launch

Start one simulator from `unitree_mujoco`:

```bash
python3 simulate_python/h1_inspire_sim.py --robot H1 --interface lo --domain 1
# or
python3 simulate_python/h1_inspire_sim.py --robot H1_2 --interface lo --domain 1
```

Start Quest teleoperation from `xr_teleoperate/teleop` in another terminal:

```bash
PYTHONNOUSERSITE=1 python3 teleop_hand_and_arm.py --arm H1 --arm-reach-gain 1.2 --input-mode controller --display-mode pass-through --ee inspire_dfx --glove-port 5005 --locomotion-input none --sim --network-interface lo
# use --arm H1_2 for the H1-2 scene
# add --disable-right-ring when the right ring sensor is faulty
```

The sender must target UDP port 5005 on the teleoperation computer and send
per-hand JSON packets with normalized finger values. With
`--disable-right-ring`, the right ring value is ignored; a partial right packet
may omit it only if it includes `"disabled_fingers":["ring"]`. Normal
five-finger operation remains the default. The Windows VRTRIX sender checkout
and proprietary SDK were unavailable here, so simultaneous acquisition from
one physical receiver and the Windows launch command are not verified.
Numerical H1/H1-2 IK/FK and the headless simulator/DDS tests pass in the `tv`
environment with `PYTHONNOUSERSITE=1`; physical Quest and glove sessions are
not available here.

For a viewer-free model smoke run:

```bash
cd unitree_mujoco
python3 simulate_python/h1_inspire_sim.py --robot H1 --interface lo --domain 1 --headless --steps 1000
# change H1 to H1_2 for the other model
```

For headless model, DDS and controller checks:

```bash
cd unitree_mujoco
PYTHONPATH=../unitree_sdk2_python python3 -m unittest \
  simulate_python.test.test_h1_inspire_models \
  simulate_python.test.test_h1_inspire_dds -v
```

Run the teleop-side routing, feedback, startup and input checks from
`xr_teleoperate`:

```bash
PYTHONNOUSERSITE=1 python3 -m unittest \
  teleop.test_h1_readiness \
  teleop.robot_control.test_h1_arm_reach_gain \
  teleop.robot_control.test_inspire_sim_worker \
  teleop.utils.test_vrtrix_glove \
  teleop.utils.test_xr_tracking_fallback \
  teleop.televuer.tests.test_hybrid_input -v
```

## Remaining checks

Software tests exercise synthetic Quest pose updates, UDP packets, both DDS
message families, sustained loopback feedback, motor responses, fixed-base
models and controller freshness. They do not verify a physical Quest session,
the VRTRIX sender/device, hand firmware, or headset rendering. No real robot
was connected or commanded. Numerical IK/FK ran under the `tv` Conda
environment, where the Pinocchio CasADi extension is available. Physical
H1/H1-2 compatibility and Inspire wiring remain unverified and are outside
this simulation-only configuration.
