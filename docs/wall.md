---
icon: lucide/box
---

# Wall demo

| Run | Starting condition |
| --- | --- |
| `pixi run normal` | All motors available |
| `pixi run failed` | One motor locked before the first frame |

Both commands use the same agent. Under `[agent]` in `config.toml`, the default `mode = "openai"`
requires a key and stops if the model is unavailable. Set `mode = "auto"` to allow local fallback
on a missing key, API error or timeout. Set `mode = "local"` to skip OpenAI.
Override the mode for one run with `--openai` or `--no-openai`. The terminal shows who chose each action.
Add `--picture out/wall.png` for before and after pictures or `--record out/wall.mp4` for video.

## Camera view

Open [Cameras](http://127.0.0.1:8191/cameras). Both demo commands serve the dashboard while running.
For a custom RUA port use the link printed by the demo. Start `pixi run viewer` first to keep the page available between runs.

**Simulation** shows the two wrist cameras and overhead view. Click **Show OpenAI inputs** to see
the exact overhead crop and active wrist image for the latest request. These stay fixed until the next
decision. The activity log shows the skill and response time. The latest simulated frames and activity
are stored locally under `out/cameras/`. Local planning skips the OpenAI images.

Click inside MuJoCo and press **O** for overhead or **V** for the active wrist. Press the same key again to orbit.

In `pixi run main`, choose a **Task** and press **Start**. The Arm 1 presets select normal
operation or a simulated gripper jam from the first frame. Editing the arm or fault fields
can switch the selection to **Custom simulation**.

**Two arms · Pick & place** runs in MuJoCo only. Both grippers start locked closed.
The arms press against opposite sides of a yellow cube, lift and carry it together,
then lower and release it. There is no wall. OpenAI receives both wrists and the overhead view.
The camera checks placement and the simulator scores the lift and carry. Edit
`[collaboration]` for start and target Y and lift height.

### Supervised Arm 1

Run `pixi run main` on the Mac. Open **Real** and check the
robot ID under `[physical]` in `config.toml` against `pixi run rua arms robots`. The controller
requires a calibrated SO-101 with the soft gripper, enabled by the operator and holding.
Keep the workspace clear and a hand on the power switch.

**Stop both arms** or **Escape** sends separate requests to Arm 1 on RUA Cloud and
Arm 2 on the local RUA server, even when idle or locked. Check each result in the
activity log and verify both arms have stopped. If motion continues, use the power switch.
An offline controller cannot receive a browser stop. Simulation Stop affects only MuJoCo.

**Set home** remembers the current five Arm 1 joint angles until the dashboard restarts.
**Home** previews that pose or the pose RUA saved when enabling Arm 1. Check the destination
and clear the whole path, including the power bank. **Confirm Home** moves Arm 1 at up to
0.18 rad/s without commanding the jaws. **Cancel** discards the preview. Home uses joint
feedback and live camera availability independently of scene detection and OpenAI.

Edit `agent/guide.md` to guide real-arm decisions. The next model request reads the saved
file. Both preview and physical runs include the current joint angles, gripper opening and
tool position. During a run the controller offers the skill for the current stage. Astra
can select it, request another view or end the run. RUA executes each selected motion.

**Live Astra** repeatedly sends a wrist image and an overhead image to OpenAI and logs the
results without moving either arm. Each request uses API credits. **Pause Astra**, leaving
the tab or starting a task ends this preview. **Show OpenAI inputs** shows the last pair.
In a physical run, an uncertain view triggers fresh observations while Arm 1 holds still.
Initial planning expires after 45 seconds. Stop and faults interrupt the run.

For a first motion check, use **Check wrist · 3°**. It previews a single slow
wrist rotation from measured joint angles. Verify that the gripper is empty and the wrist,
camera and cable have room to rotate before clicking **Confirm & rotate wrist 3°**. Stay on the tab.
The arm holds the new angle. **Stop** or Escape requests a stop. This check uses both live feeds
and RUA feedback. It does not locate the cube, move toward it or command the jaws.

**Analyze only** sends both views to OpenAI without motion. Both Arm 1 tasks use the fixed
power bank to locate the table relative to the arm. It compares the projected cube silhouette
with the configured cube size and logs the estimated distance to the green patch.

1. Verify the bank matches the dimensions and placement on screen. The near end distance is
   measured from the centre of the rotating base. The whole bank, its top and two sides must be
   visible. Keep the bank and camera fixed. The camera cannot verify the bank's position relative
   to the base. An incorrect placement shifts every target.
2. Start with the yellow cube on the arm's left and the green marker on its right. This resolves
   the ambiguity between the two ends of the wall. Check that the jaws are empty and the path is clear.
3. Choose the task below. **Start** authorizes one physical run without another prompt. The controller
   checks the path, joins a recorded RUA session and rechecks the scene. Stay on this tab.
   Camera checks can miss hazards.

**Arm 1 · Pick & place** starts with empty jaws. Astra selects `approach`, which opens
the jaws and moves above the cube. It sees fresh images before choosing `grasp_lift`.
Jaw feedback must indicate a possible grip before lifting. After lifting, Astra reviews both
views for a held cube before choosing `carry_place`. The USB camera checks placement.

**Arm 1 · Locked gripper push** requires empty, already closed jaws and healthy arm feedback.
The controller blocks gripper commands and monitors the opening. It never disables a physical motor.
OpenAI checks both views before each push around the far end of the wall. The controller remeasures
the cube after each push, stopping on lost progress or after six pushes. A real motor fault blocks both tasks.

### Record and replay

Run `pixi run main` and open [Record & replay · Both arms](http://127.0.0.1:8191/cameras?mode=sequence).
For Arm 2, keep `pixi run arm2` running. Each arm has its own controls.
Choose **Sequence 1–4** to keep separate recordings. Edits stay in a browser draft.
**Save sequence** writes Sequence 1, named **Fail push**, to
`sequences/fail-push.json` and Sequence 2, named **Pick and place**, to
`sequences/pick-and-place.json`. The dashboard shows the saved path.
**Reset sequence** removes only the selected file and returns to Step 1.

1. Support the arm with empty jaws before choosing **Record mode · torque off**.
   Move it by hand and press **Record Arm 1**, **Record Arm 2**, or both for the current
   step. Recording a pose saves only the five joints.
2. Press **Next step** to start the next set of actions. Each step accepts one action
   per arm, which can be a recorded move, Open, or Close. Two actions in the same
   step run simultaneously. Close defaults to 12° and Open to 30°. The recorder
   clamps saved and new angles to each arm’s calibrated range and logs changes.
   Optionally enter a pause in seconds and press **Set pause** before **Next step**.
   Playback waits after both actions in that step finish.
   Drag a step heading to reorder its Arm 1 action, Arm 2 action, and pause together.
   A recorded arm action can only be removed, then recorded again.
   The list shows step numbers until a heading is opened. Opening a step draws the
   recorded arm poses from the MuJoCo link positions and reveals the angles and controls.
3. Use **Hold for playback** on each participating arm. Check that the arms have
   separate, clear paths. The two controllers do not check collisions with each other.
   **Move here** or **Run step** executes just one row. **Run sequence** executes
   all steps in order, running both arms together when a step has two actions. Stay on the tab.
   **Stop both arms** interrupts playback.

The browser also keeps a draft. Previous Arm 2 poses import as joint moves
only. Reinsert gripper actions before playback. Astra preview is independent of playback.

### Local Arm 2 on Mac

The second wrist uses the USB camera named in `[live_cameras].arm2`. Its video works
independently of the controller. The local controller uses the serial and port in
`[local_arm2]`. Automated vision tasks move Arm 1 only.

[Arm 2 wrist preview](http://127.0.0.1:8191/cameras?mode=arm2) works independently of
Arm 1 and the overhead camera. **Live Astra** sends only fresh Arm 2 wrist images and
logs the next skill. The goal in `agent/arm2.md` is the clear tabletop to the right
of the green package. Arm 2 motion for this task is **planned**.

1. For first setup, install the [SO-101 tool](https://github.com/Hebbian-Robotics/so101/releases/tag/v0.1.9)
   at `third_party/so101-tool/so101` if missing. With the arm supported, torque off and
   its server stopped, run `pixi run calibrate-arm2`. Follow the
   [calibration guide](https://github.com/Hebbian-Robotics/rua/blob/main/docs/so101-calibration.md).
   **Calibrate arm** and **Save** must create both `setup.toml` and `calibration.json`.
2. Once setup releases the port, run `pixi run arm2` in a separate terminal.
   Leave it running for local feedback and Stop. Check the status under the Arm 2 camera.

### Live vision on Mac

1. Sign in with `pixi run rua auth login` if needed. Run `pixi run viewer` and open
   [Live](http://127.0.0.1:8191/cameras?mode=live). Allow camera access for the terminal if macOS asks.
2. Wait for six green checks covering RUA Cloud, Arm 1 feedback, the wrist and USB cameras, frame timing
   and OpenAI model access. The viewer checks model access without sending images. Preview both views
   and make sure the USB crop shows the tabletop.
3. Click **Start** to send one wrist image and one USB crop to OpenAI. It describes the yellow cube,
   black power bank and green marker and suggests a skill. **Show OpenAI inputs** displays that pair.
   Use **Start again** from the live feeds for another assessment. The viewer cannot move the arm.

The **Activity log** appears beside the live cameras or above them on narrow screens. It shows connection
changes, requests, camera observations, suggested skills and errors, newest first. The tab keeps up to
100 live events until you reload the page.

The viewer matches the RUA capture timestamp to the nearest USB frame received on the Mac. It rejects
frames older than 1.5 seconds or more than 500 ms apart. This is an estimate. The cameras have separate clocks.
Adjust `[live_cameras]` in `config.toml` and restart the viewer if the setup changes. Use the published
wrist name for `arm1` and the external Mac camera name for `usb_device`. Set `usb_crop` to left, top,
width and height in even pixels within the 1280 × 720 image. The crop does not calibrate physical positions.

## Scene

```text
       ┌─────────────┐
       ↑      ║      ↓
   [block]    ║   [GOAL]
              ║
             ARM
```

Edit `config.toml` in the repository root, save and restart. Positions are in millimetres from the working arm.
Positive X points forward, positive Y points left. The cube and goal use their centres.
The wall uses its near end in X and centre in Y. It stands on the table along X.

| Setting | Effect |
| --- | --- |
| `robot.active_arm` | 1 uses the first base. 2 uses the opposite base and mirrors the scene. |
| `failure.arm` | Omit to follow the working arm. Set 1 or 2 to lock a motor on a specific arm. |
| `failure.motor` | `gripper`, `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex` or `wrist_roll` |
| `cube`, `wall`, `goal` | Positions and sizes of the three objects |
| `home_degrees` | Starting joint angles in degrees. Use the browser viewer's Simulation sliders to explore poses. |
| `agent` | Planning mode, OpenAI model and timeout in seconds for each decision |

Both arms load for every run. Only the working arm handles the cube.
Locking the idle arm leaves the working gripper available. A gripper fault locks the jaws shut
and disables motor torque. Other joints lock at their starting angles. If a required motion fails,
the controller stops. Recovery for those joints is **planned**.

## Sequence

1. Read jaw opening through RUA. Open jaws allow picking. Closed jaws allow pushing without a gripper command.
2. Capture overhead and active wrist views in one physics step. Send them with the opening and available skills to OpenAI.
   The model reports object centres and selects one skill, requests another view, reports completion or stops.
3. Check the wall and goal against their calibration. Refine the cube centre and angle in a fresh image.
4. Check reach and collisions, execute the skill through RUA, then observe again.
5. Confirm the goal with the camera. Only after the run does the simulator score the true position.
