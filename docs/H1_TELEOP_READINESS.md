# H1 / H1-2 teleoperation readiness

Base: feat/vrtrix-teleop at f6cd3d620bc1be8d4d84e990bbf092f5b22d4f01. Status: partial, NOT hardware-ready.

## Existing implementation
- H1: `--arm H1`, 4 joints per arm, unitree_go DDS; left arm slots 16–19 and right 12–15.
- H1-2: `--arm H1_2`, 7 joints per arm, unitree_hg DDS; left 13–19 and right 20–26.
- Both IK classes and URDF assets already exist. Quest controller tracking and VRTRIX packet parsing are reused.
- Inspire DFX uses rt/inspire/cmd and rt/inspire/state. VRTRIX input is explicitly simulation-only. The existing receiver handles one latest hand sample, not independent simultaneous two-hand streams.
- This branch corrects per-arm recording sizes, includes VRTRIX hand data in recording, and seeds H1/H1-2 startup commands from fresh measured state instead of zeros. H1-2 mode_machine is taken from the received state. Missing initial state times out. No new real-hardware glove control is enabled.

## Simulation blockers
Companion repository: https://github.com/panuza1/unitree_mujoco at 133b05baeab0213d711c8864db8525692172c733.
- H1 model exists but has ball-hand geometry rather than a driven Inspire pair; H1-2 scene is handless.
- g1_inspire_sim.py and g1_inspire_bridge.py are G1-specific. Do not launch them for H1.
- Generic bridge chooses HG only for g1; H1-2 requires HG and explicit DDS slot mapping because hip roll/pitch actuator order differs from DDS. Check all joint and sensor mappings before enabling commands.
- Build and validate a fixed-base H1/H1-2 + Inspire model, with 12 hand channels and separate arm/hand DDS messages. Match exact left/right wire ordering and normalized angle convention. Keep DDS domain 1, interface lo. Do not enable locomotion.
- Once an appropriate simulator is running, use the existing teleop entrypoint from the teleop directory with `--arm H1` or `--arm H1_2`, `--input-mode controller --display-mode pass-through --ee inspire_dfx --glove-port 5005 --locomotion-input none --sim --network-interface lo`. Port 5005 is an example and must match sender. This is a target command, not a verified runnable end-to-end procedure.

## Real hardware gates
Official service source: https://github.com/unitreerobotics/dfx_inspire_service/blob/master/inspire_h1.cpp. Verify actual service namespace, message layout, firmware, supported robot variant, hand mounting, power and RS485 wiring for the exact RH56 model. Do not infer pinout or voltage from G1. Do not remove the real-glove guard until state validation, command bounds, stale-input behavior, inactive-hand handling and shutdown are tested. Verify robot mode entry/exit and E-stop with the vendor's H1 procedures and supported fixture. No live robot commands are authorized by this document.

## Tests
From repository root, run `python -m unittest teleop.test_h1_readiness teleop.utils.test_vrtrix_glove`, existing arm lifecycle tests, and an H1/H1-2 DDS simulation integration test after the companion model/bridge is available. Runtime and physical verification are pending.
