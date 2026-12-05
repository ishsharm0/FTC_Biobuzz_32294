# BIOBUZZ 32294 Quick Start

## 1. Install

- [Android Studio](https://developer.android.com/studio). Let it install the Android SDK on first launch.
  It also brings the Java the build uses; no separate JDK needed.
- [Git](https://git-scm.com/downloads) (macOS: `xcode-select --install`).

Clone `https://github.com/ishsharm0/FTC_Biobuzz_32294.git` (work goes on `main`), open it in Android Studio and let Gradle sync.
**Build → Make Project** should end in `BUILD SUCCESSFUL`. If Android Studio offers to upgrade Gradle
or the Android Gradle plugin, say no.

From a terminal: `./gradlew :TeamCode:assembleDebug` (set `JAVA_HOME` to Android Studio's
`Contents/jbr/Contents/Home` on macOS if your system Java is older than 17).

## 2. Deploy

**macOS, no Android Studio needed:** `./deploy` from the repo root. It builds on your normal Wi-Fi,
switches to the robot's Wi-Fi (`32294-B`), pushes, and switches back.

| Command | Does |
| --- | --- |
| `./deploy` | Sloth hot-reload of TeamCode in a few seconds; a full install when anything outside TeamCode's Java changed |
| `./deploy full` | full APK install, restarts the Robot Controller app |
| `./deploy log` | robot logcat until Ctrl-C |
| `./deploy status` | Wi-Fi and adb state |

One-time setup:
1. `./deploy setup` (asks for your Mac password once) so the script can read which Wi-Fi you're on.
2. Create `.deploy.local` (gitignored) with the passwords. macOS doesn't let scripts use saved Wi-Fi
   passwords, so the script needs both the robot's and the one for each network it should return you to:
   ```
   ROBOT_SSID=32294-B
   ROBOT_PASS=<robot Wi-Fi password>
   WIFI_PASS_My_Hotspot=<password>   # network name with spaces and symbols as _
   ```
   If you return to a phone hotspot, keep its Personal Hotspot screen open so the Mac can find it again.

A Control Hub plugged in by USB is used directly, without switching Wi-Fi.

**Android Studio:** plug in the hub by USB, or join its Wi-Fi and run `adb connect 192.168.43.1:5555`,
then Run ▶ with the **TeamCode** configuration.

## 3. Robot configuration

Names in the Driver Station's active config must match exactly:

| Name | Device | Needed by |
| --- | --- | --- |
| `frontLeft`, `backLeft`, `frontRight`, `backRight` | drive motors | everything |
| `intake` | front intake motor | optional |
| `transfer` | rear outtake feed motor | optional |
| `pinpoint` | goBILDA Pinpoint (I2C) | Park Auto, Launch Park Auto |
| `Webcam 1` | USB camera | optional |

## 4. OpModes

| OpMode | What it is |
| --- | --- |
| **Main TeleOp** | robot-centric drive. Left stick drive/strafe, right stick turn, RT intake in, LB intake out, LT shoot (transfer + turret), RB slow, Y show HIVE target (rumbles in scoring range). X / B in INIT picks blue / red |
| **Dec5 TeleOp** | Main TeleOp without the camera (webcam stays off). Same controls minus Y. Move Forward Auto hands off to it |
| **Park Auto** | Pedro: back on the alliance wall beside the loading zone, slides into it. LEAVE 3 + PARK 5 |
| **Launch Park Auto** | Pedro: front on the audience wall, three single shots into the raised CELL, then park |
| **Path Test** | Anay's Pedro1 curve, for tuning: back on the audience wall facing up the field, curves up the alliance side of the hive. Telemetry shows how far it strays from the path and how close it ends. Run Odometry Check first |
| **Move Forward Auto** | no odometry, no camera: drives straight forward at `POWER` for `DRIVE_SECONDS` to leave and park. Point the front at the parking zone |
| **Timed Leave** | no odometry: drives forward for `DRIVE_SECONDS`. Use when the Pinpoint isn't working |
| **Drive Setup** | robot on a stand: spins each drive motor, you say which wheel and which way, it shows the lines for `Constants.java` and lets you test-drive that setup |
| **Odometry Check** | push the robot forward, left, then turn it: says if the Pinpoint pods are swapped, reversed or offset wrong. Run it before trusting any Pedro auto |
| **DEBUG** | every motor and servo one at a time; DRIVE CHECK page verifies the drive motor directions |
| **AprilTag Demo** | live AprilTag detection: a top-down radar of every tag, distance and angles to the target, hold LB to face it or RB to drive up and stop square in front of it, B to lock onto a tag. Watch the camera on the Driver Station: during INIT, menu → Camera Stream. Set `CAMERA_ON_BACK` if the webcam faces backward |

In the Pedro autos, during INIT on gamepad1: X / B picks blue / red, dpad up/down sets a start delay.
Telemetry says where to place the robot.

Drive motor names and directions live in one place, `pedroPathing/Constants.java`. If driving is wrong,
run **Drive Setup** and copy the lines it shows into that file.

## 5. Tuning

- **Pedro:** paths aren't trustworthy until tuned. Run **Odometry Check** first: if the pose is wrong,
  every auto drives wrong. Then deploy, join the robot Wi-Fi, open
  `http://192.168.43.1:10158`, run Mecanum → Pinpoint → Foresight → Tests, and paste each result into
  `pedroPathing/Constants.java`.
- **Launcher:** `RearLauncher.FEED_SECONDS` is a guess. Adjust until one pulse fires exactly one ball.
- **Robot size:** set `Field.ROBOT_LENGTH` / `ROBOT_WIDTH` to the real bumper-to-bumper size; the auto paths use them.
- Field positions are in `Field.java`, the paths in `opmodes/AutoPaths.java`. Run `./gradlew :TeamCode:testDebugUnitTest`
  after changing them: the tests check the robot stays clear of the walls and the HIVE frame.

## Stuck?

- **"Cannot resolve symbol"** → File → Sync Project with Gradle Files (then File → Invalidate Caches).
- [FTC Docs](https://ftc-docs.firstinspires.org), [Game Manual 0](https://gm0.org), [Pedro Pathing](https://pedropathing.com).
