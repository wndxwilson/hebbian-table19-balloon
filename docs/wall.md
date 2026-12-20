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
