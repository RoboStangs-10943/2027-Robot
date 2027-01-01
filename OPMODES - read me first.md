# Opmode copy of the 2027 swerve code

This is a separate copy of Jackson's "YAGSL Swerve - CommandsV2 with PathPlanner, PhotonVision (NO OPMODE)" project, as
it was uploaded on 26 December 2026 at 9:39 PM. This is version 3, made on 27 December. The original hasn't been changed. This copy still uses WPILib 2027 Alpha 8, Commands v2, YAGSL and PathPlanner.

**It has never run on a robot.** See "What was checked" below.

## What you pick in the Driver Station

| Mode | Opmode | What it does |
|---|---|---|
| Teleop | Normal Driving | The same sticks and buttons as before |
| Autonomous | Do Nothing | Stands still. This was "None" in the dashboard chooser |
| Autonomous | New Auto, and any other PathPlanner auto | Runs that auto, then stands still |
| Utility | Live Tuning | Keeps the drive free for tuning from the dashboard |

Make a new auto in PathPlanner, deploy, and it appears in the list by itself.

## What changed in the code

- **Robot.java** extends `OpModeRobot` instead of `TimedRobot`. `autonomousInit()`, `teleopInit()` and `utilityInit()`
  are gone, because each one is now a class in the `opmodes` folder.
- **opmodes/** is new. `CommandOpMode` holds what they all share, so read that one first.
- **RobotContainer.java** keeps the same controls. The buttons now belong to Normal Driving, and the dashboard auto
  chooser is gone. The cameras are switched on here (see below).
- **SwerveDriveSubsystem.java** gained `stop()` and `holdStill()`. Nothing else in it changed.
- **deploy/pathplanner/settings.json** matches the swerve files (see "PathPlanner settings").
- **PhotonVisionSubsystem.java, Constants.java, the swerve files and vendordeps/** are exactly Jackson's. (The drive gear
  ratio in the swerve files changed later, on 31 December. See "The gear ratio". The kind of camera changed on 1 January,
  from the Arducam OV9281 to the Thriftiest Cam.)
- **src/test/** gained `OpModeTest`, which plays the part of the Driver Station in simulation.

## The cameras were switched off in the upload

In the uploaded project, nothing creates `PhotonVisionSubsystem`, so its four cameras never start. An older copy inside the
project's own build file, from 9:23 PM, still has the line in `RobotContainer.java`:

```java
private final PhotonVisionSubsystem vision = new PhotonVisionSubsystem(swerve::getHeading, swerve.createVisionForwardingEstimator(), swerve::getSimPose);
```

It was gone by 9:38 PM, along with a few unused imports in other files. That looks like an automatic clean-up, because the
editor sees `vision` as unused. This copy has the line back, with `@SuppressWarnings("unused")` above it so that a clean-up
leaves it alone. The original project needs the same line, and
`import first.robot.subsystems.vision.PhotonVisionSubsystem;` at the top.

## Three things that act differently from before

1. **The sticks and buttons only work in Normal Driving.** Before, they could also take over during autonomous.
2. **The robot stands still when an auto ends**, and when no opmode is selected.
3. **An auto is loaded when you pick it**, not when the code starts. If one is broken, the error appears when you pick
   it, and the rest of the code keeps running.

## Add your own opmode

Copy `NormalDriving.java`, rename the class, and change the name in `@Teleop(name = "...")`. Use `@Autonomous` or
`@Utility` for the other modes. Keep the `super.start()` line, because it stops whatever ran before.

## Before you trust the cameras

These are the values from Jackson's file, and the positions are placeholders:

| Camera | Forward | Left | Up | Tilted up | Faces |
|---|---|---|---|---|---|
| `frontRight` | 10 in | -10 in | 8 in | 15 degrees | forwards |
| `frontLeft` | 10 in | 10 in | 8 in | 15 degrees | forwards |
| `backRight` | -10 in | -10 in | 8 in | 15 degrees | backwards |
| `backLeft` | -10 in | 10 in | 8 in | 15 degrees | backwards |

- The names have to match the camera names in PhotonVision exactly.
- Measure the positions on the real robot, from the middle of the robot at floor level.
- The field is WPILib's default one, the 2026 field, until the 2027 field is out.
- All four look forwards or backwards. Sideways at midfield, the pretend robot saw no tags at all.

If the positions are wrong, the robot will think it's somewhere else, and "forward" on the sticks can drift. To drive without
the cameras, comment out the `vision` line in `RobotContainer.java`.

PhotonVision on the camera computer should match the version in `photonlib.json`,
`dev-v2027.0.0-alpha-2-88-g14cc2298`.

## PathPlanner settings (different from the original)

In the original, New Auto and the X button end the moment they start, because PathPlanner's settings don't match the
swerve files. These values in `src/main/deploy/pathplanner/settings.json` match in this copy:

| Setting | Original | This copy | Where it comes from |
|---|---|---|---|
| `driveGearing` | 5.36 | 6.821052631578947 | `physicalproperties.json`, drive gear ratio |
| `flModuleX`, `flModuleY` | 0.276, 0.276 | 0.254, 0.254 | `frontleft.json`: 10 in, 10 in |
| `frModuleX`, `frModuleY` | 0.276, -0.276 | 0.254, -0.254 | `frontright.json`: 10 in, -10 in |
| `blModuleX`, `blModuleY` | -0.276, 0.276 | -0.254, 0.254 | `backleft.json`: -10 in, 10 in |
| `brModuleX`, `brModuleY` | -0.276, -0.276 | -0.254, -0.254 | `backright.json`: -10 in, -10 in |

PathPlanner uses metres and the swerve files use inches, so 10 in is 0.254 m. In simulation with a pretend drivetrain, New
Auto runs for about 5 seconds and stops where it should, and X drives to its point.

These already matched, so they stay the same: wheel radius (0.0508 m, a 4 in wheel), motor (Kraken X60) and current limit
(40 A, which is what YAGSL uses when the swerve files don't say).

### Still yours to set

Nothing in the swerve files gives these, so they're unchanged:

- **Mass, 74.088 kg.** That's about 163 lb. `Constants.java` works out 57.9 kg, but nothing uses that number.
- **MOI, 6.883.** How hard the robot is to turn.
- **Wheel grip (`wheelCOF`), 1.2.**
- **Bumper size, 0.9 m by 0.9 m.** This only changes the drawing in PathPlanner.
- **True max drive speed, 4.5 m/s.** Measure it on the real robot. See the warning below.

### The gear ratio

On 31 December 2026 the code moved from WCP's X1 gears (7.67) to the **X2** gears (6.82), the set we picked for the Swerve
X2i modules. WCP's X1/X2 kit has the parts for both, and three sizes of motor gear. WCP's own table for X2 (manual page
"Ratio Options"):

| Motor gear | X2 drive ratio | Number to type | Top speed with nothing slowing it (Kraken X60) |
|---|---|---|---|
| **10 teeth (what the code uses)** | **6.82** | 6.821052631578947 | 15.35 ft/s |
| 11 teeth | 6.20 | 6.200956937799043 | 16.89 ft/s |
| 12 teeth | 5.68 | 5.684210526315790 | 18.42 ft/s |

X2 also needs the **16 tooth** second gear. The 18 tooth one is for X1. The steering ratio is 12.1 for every set.

The code uses 10 teeth because the old number, 7.67, was X1 with that gear. **Count the teeth when the modules are built.**

**If the ratio changes, change it in both places and set the top speed too**, or autos will stop working again. With a 40 A
limit, PathPlanner needs `maxDriveSpeed` to be above these:

| Drive ratio | `maxDriveSpeed` must be above |
|---|---|
| 7.67 | 3.8 m/s |
| 6.82 | 4.3 m/s |
| 6.48 | 4.5 m/s |
| 6.20 | 4.7 m/s |
| 5.89 | 4.9 m/s |
| 5.68 or 5.67 | 5.1 m/s |
| 5.40 | 5.4 m/s |
| 5.15 | 5.6 m/s |
| 4.73 | 6.1 m/s |

We have 4.5 m/s, which is enough for 6.82 but **not** for the 11 or 12 tooth motor gear.

Go a little over, because right at the limit PathPlanner plans a very slow path. These are for simulation. On the real robot,
measure the top speed and set the current limit you really use.

**New Auto and X now move the robot**, so test them with the wheels off the ground.

## Try it

1. Unzip it somewhere outside Google Drive, such as `Documents`, because Drive syncing can break builds.
2. Open the folder in **2027_alpha8 WPILib VS Code** while online. The first build downloads the libraries.
3. In the terminal, run `.\gradlew.bat build`. This also runs the tests. If only a test fails, keep the message, because it says which
   part didn't act as planned. `.\gradlew.bat build -x test` builds without the tests.
4. Run `.\gradlew.bat simulateJava` and try each opmode.
5. On the robot, start with **the wheels off the ground** and someone ready to disable it:
   - Pick Normal Driving, enable, and try the sticks. Hold Y, let go, and check that the sticks still work. X and Y
     drive to a set point by themselves, so keep hands clear.
   - Disable. The wheels should stop.
   - Pick New Auto and enable. The wheels should stop when it ends.
   - Then select nothing. If it will still let you enable, the sticks should do nothing.

The module positions and CANcoder offsets in the swerve files are the same as in the original, so they still need the real
robot's numbers before it drives on the floor.

## What was checked

On a cloud computer, not on a robot:

- **Compiled:** all the robot code, against the exact libraries in Jackson's own build, PhotonLib and YALL included.
- **Run in simulation:** Robot, the opmodes, the controls, PathPlanner, YALL, PhotonLib and the four simulated cameras, with a
  pretend drivetrain in place of the real swerve code. All 6 tests passed. Disabling, switching opmode or deselecting it in
  the middle of an auto stopped the pretend robot each time.
- **Cameras correcting the position:** with the pretend wheels reading 10% too far, New Auto still ended within 2 cm of where
  the robot thought it was, and X still drove to its point.

Not checked:

- a real Gradle build, because the library download sites are blocked there
- the real swerve code and motors in simulation, because they need CTRE's own simulation files
- the camera pictures, and real cameras. The picture parts were left out, and an older OpenCV did the camera maths
- the real Driver Station and the robot
