# Teach one fixed-position bottle pick

Experimental real-hardware path for G1_23, G1_29 and H1 with the existing Inspire DDS bridge. H1_2 hand control remains blocked. No trained weights are included. Keep the base stationary and use the same camera view, bottle, table, initial posture, hand calibration and ring setting throughout. This baseline cannot verify that a bottle is present or detect a secure grasp.

## 5 and 6 · Check the actual rig

From the repository root, with the local DDS interface and model selected, run the subscriber-only check. Example for H1 on eno1:

```bash
python -m teleop.tools.check_h1_hardware --robot H1 --interface eno1
```

Resolve errors before motion. A shoulder yaw violation includes side, radians and limits. Do not widen the limits. Verify the installed hand driver, normalization and both gloves onsite. The DFX option names a software interface. RH56DFQ compatibility depends on the installed bridge. Confirm manual arm and hand operation together before recording.

Physical sessions can switch robot mode and publish holds during initialization, **before r**. Use the site's approved support, operator and emergency-stop procedure. The keyboard is not an emergency stop. Never start from an unverified pose.

## 7 · Record successful demonstrations

In the existing working real Quest controller and VRTRIX command from teleop/, keep the verified model, network, mode and authorization options. Use these settings once each:

```text
--input-mode controller --ee inspire_dfx --glove-port 5005 --enable-real-glove
--locomotion-input none --record-demo --task-dir ../data --task-name bottle
--task-goal "Pick up the bottle" --image-transport zmq --headless
```

Set --img-server-ip to the working ZMQ server. Even pass-through now requires this server for --record-demo. Use --disable-right-ring consistently if needed. Press r to begin manual control. At the common start pose, press s, reach, close, lift briefly and press s again within 10 seconds. Save before resetting for another demonstration. Press q to quit. Inspect the saved images and actions. Select only successful, similarly timed episodes with both controllers and gloves tracked. Keep separate episodes for validation.

Each episode contains data.json and JPEG images. The learner uses color_0 (left view for stereo) and qpos in left arm, right arm, left hand, right hand order. Each arm has 4, 5 or 7 values for H1, G1_23 or G1_29. Each hand has six normalized values. Observation and action times use host monotonic seconds relative to episode start. They are software sampling times, without camera exposure or hardware clock synchronization.

## 8 · Train and inspect offline

From the repository root use Python 3.10+, NumPy and Pillow 9.1+. Recording also requires the existing XR environment with OpenCV. Replace the folders with the actual successful episodes. The final folder is held out. Two distinct episodes are the software minimum, not a reliable training set.

```bash
python -m teleop.tools.manipulation H1 data/bottle/episode_0000 data/bottle/episode_0001 data/bottle/episode_0002 --output bottle.npz
python -m teleop.tools.manipulation H1 data/bottle/episode_0002 --preview bottle.npz > preview.jsonl
python -m unittest teleop.test_bottle_pick teleop.test_h1_recording
```

The CPU baseline fits ridge regression to action minus measured pose using 12 by 8 RGB, joint positions and elapsed phase. Compare held-out mean absolute errors against hold_arm_rad and hold_hand. Review the guarded predictions versus measured and demonstrated positions through reach, grip and lift. Preview uses recorded feedback, so it cannot establish closed-loop performance. Do not proceed with rejected frames, poor predictions or a model that fails to improve on holding still.

## 9 · Supervised policy trial

After onsite review, use the same authorized stationary arm setup in teleop/ with --ee inspire_dfx, --locomotion-input none, explicit --network-interface, the same camera and --policy ../bottle.npz. Remove glove, recording, IPC and return-home options. Both --authorize-hardware-movement and matching --confirm-hardware-mode remain required. The policy consumes no Quest or glove input. Press r only when cleared. Press q to end early. The window is the shorter of median training duration and --policy-seconds (default 5, maximum 10). End of window exits the controller. Plan for loss of grip or support during shutdown.

The runner limits changes to 0.02 per update relative to measured position and uses zero feedforward torque. It preserves thumb opposition. Scene, start pose, range, tracking and stale-frame checks are heuristics. There is no collision, force or drop detection. Verify actual motion, gravity compensation, stopping behavior and pickup success on the rig before relying on the policy. Record trial counts, successful lifts and drops separately.
