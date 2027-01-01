# How our robot code works

This is the map of the code: what each file does, how the files link up, and where to go to change something. The code files
also have notes inside them, next to the parts they explain.

Checked against the code on December 28, 2026. If you change how something works, change its note too.

**Jump to:** [Words you need](#words-you-need) · [From power on to wheels moving](#from-power-on-to-wheels-moving) ·
[What each file does](#what-each-file-does) · [Modes and buttons](#modes-and-buttons) · [Swerve settings](#swerve-settings) ·
[Autos](#autos) · [Cameras](#cameras) · [Where do I change this?](#where-do-i-change-this) ·
[When something doesn't work](#when-something-doesnt-work) · [Known problems](#known-problems)

**Whenever a change could make something move, test it with the robot on blocks and someone ready to disable it.**

## Words you need

| Word | What it means |
|---|---|
| **Swerve** | Four wheels that can each drive and steer, so the robot can move any way while it turns |
| **Module** | One of those four wheels, with its two motors and its sensor |
| **Subsystem** | One part of the robot, like the swerve. Only one command can use it at a time |
| **Command** | Something the robot does, like "drive with the sticks" or "stand still" |
| **Default command** | What a subsystem does when nothing else is using it |
| **Opmode** | One of the choices in the Driver Station, like Normal Driving |
| **Pose** | Where the robot is (x and y, in meters) and which way it faces |
| **Odometry** | Working out the pose from how far the wheels turned and what the gyro says |
| **Field relative** | "Forward" is always the same way on the field, whichever way the robot is facing |
| **CAN ID** | The number each motor and sensor has on the robot's wiring, so the code knows which is which |
| **Deploy** | Put the code on the robot. Everything in `src/main/deploy` is copied over too |

## From power on to wheels moving

### When the code starts

```mermaid
flowchart TD
    Main["Main.java"] --> Robot["Robot.java"]
    Robot --> RC["RobotContainer.java"]
    RC --> Swerve["SwerveDriveSubsystem.java"]
    RC --> Vision["PhotonVisionSubsystem.java"]
    RC --> Xbox["Xbox controller"]
    Swerve --> SF["deploy/swerve settings"]
    Swerve --> PP["deploy/pathplanner settings"]
    Robot --> Modes["The list of opmodes in the Driver Station"]
```

1. [`Main.java`](src/main/java/first/Main.java) starts [`Robot.java`](src/main/java/first/robot/Robot.java).
2. `Robot` makes [`RobotContainer`](src/main/java/first/robot/RobotContainer.java), which makes every part of the robot: the
   swerve, the cameras and the controller.
3. The swerve reads its settings files and sets up the 8 motors, the 4 wheel sensors and the gyro. Then it tells PathPlanner
   how to drive our robot.
4. `Robot` sends the list of opmodes to the Driver Station. Files in the `opmodes` folder are found by themselves because of
   their `@Teleop`, `@Autonomous` or `@Utility` line. PathPlanner autos are added by name.
5. The robot stands still until someone picks an opmode and enables it.

### Every 20 milliseconds after that

This happens 50 times a second, in every mode. It's the `CommandScheduler` line in `Robot.robotPeriodic()`.

1. The swerve updates where it thinks the robot is, from the wheels and the gyro. If the alliance has just arrived or changed,
   it also makes sure ["forward"](#which-way-is-forward) is still away from the driver.
2. The cameras correct that, if they can see an AprilTag.
3. Whichever command has the swerve runs once: the sticks, a button, an auto, or standing still.

The opmode checks its own buttons 50 times a second too.

### From the stick to the wheels

```mermaid
flowchart LR
    A["Left stick"] --> B["driveStream: deadband, red flip, times top speed"]
    B --> C["driveFieldRelative: which way is that for the robot?"]
    C --> D["YAMS: speed and angle for each wheel"]
    D --> E["8 Kraken motors"]
```

1. **RobotContainer** reads the sticks. `driveStream` ignores tiny movements, flips the left stick on the red alliance, and
   turns the rest into a speed. Full stick is 4 meters per second, or 1 full turn per second.
2. **SwerveDriveSubsystem** gets that speed in `driveFieldRelative()`. YAMS uses the robot's heading to work out what "away
   from the driver" means for the robot right now.
3. **YAMS** works out how fast each wheel should go and where it should point. If that's more than the wheels can do, it slows
   all four by the same amount, so the robot still goes the right way.
4. The **motors** do it, using the gains in the swerve settings to get to the right speed and angle.

### Which way is forward?

On the field, 0 degrees always faces the **red** wall. So a robot facing away from its driver is at 0 degrees on blue, but at
180 degrees on red. The code doesn't know the alliance when it starts, so
[`ForwardDirection.java`](src/main/java/first/robot/subsystems/swervedrive/ForwardDirection.java) remembers where the heading
came from:

| Where the heading came from | What it means | If the alliance arrives late, or changes |
|---|---|---|
| The start of the code | "Facing away from the driver". It's a guess, so **start the code with the robot facing away from the driver** | It turns around to match |
| Menu + View | "Facing away from the driver right now" | It turns around to match |
| An auto | The real direction on the field | It stays |
| A camera that has settled the heading | The real direction on the field | It stays |

**Menu + View also works before the robot is enabled**, as long as Normal Driving is the mode that's picked. It only resets
which way is forward and doesn't move anything. A, X and Y do nothing until the robot is enabled.

## What each file does

### Robot code, in `src/main/java/first`

| File | What it's for | What it links to |
|---|---|---|
| [`Main.java`](src/main/java/first/Main.java) | Where Java starts. Never needs changing | Starts `Robot` |
| [`Robot.java`](src/main/java/first/robot/Robot.java) | Runs in every mode. Keeps the CommandScheduler going, and lists the autos | Makes `RobotContainer`. Every opmode is given it |
| [`RobotContainer.java`](src/main/java/first/robot/RobotContainer.java) | **The middle of everything.** The sticks, the buttons and all the parts of the robot | Makes the swerve and the cameras. Used by every opmode |
| [`Constants.java`](src/main/java/first/robot/Constants.java) | Mostly leftovers from the example project. **Changing these numbers doesn't change the robot** | `Robot` uses one, and that one has no effect |
| [`CommandOpMode.java`](src/main/java/first/robot/opmodes/CommandOpMode.java) | What every opmode shares: check the buttons, and stop the robot at the start and end | The other opmodes are built on it |
| [`NormalDriving.java`](src/main/java/first/robot/opmodes/NormalDriving.java) | Turns on the sticks and buttons | `startDriving()` and `configureDriverBindings()` in `RobotContainer` |
| [`DoNothingAuto.java`](src/main/java/first/robot/opmodes/DoNothingAuto.java) | An auto that stands still | Only `CommandOpMode` |
| [`PathPlannerAutoMode.java`](src/main/java/first/robot/opmodes/PathPlannerAutoMode.java) | Runs one PathPlanner auto | Added by `Robot`. Loads the auto with `buildAuto()` in `RobotContainer` |
| [`LiveTuning.java`](src/main/java/first/robot/opmodes/LiveTuning.java) | Keeps the swerve free, so it can be tuned from a dashboard | `liveTuningCommand()` in `RobotContainer` |
| [`SwerveDriveSubsystem.java`](src/main/java/first/robot/subsystems/swervedrive/SwerveDriveSubsystem.java) | Everything that moves the robot, and where the robot is | Reads `deploy/swerve` and `deploy/pathplanner`. Used by the sticks, buttons, autos and cameras |
| [`ForwardDirection.java`](src/main/java/first/robot/subsystems/swervedrive/ForwardDirection.java) | The rules that keep "forward" pointing away from the driver on both alliances | Used by `SwerveDriveSubsystem` |
| [`PhotonVisionSubsystem.java`](src/main/java/first/robot/subsystems/vision/PhotonVisionSubsystem.java) | The four cameras: their names and where they are on the robot | Sends what it sees to the swerve |
| [`RobotConfig.java`](src/main/java/com/pathplanner/lib/config/RobotConfig.java) | **Not our code. Leave it alone.** A copy of one PathPlanner file with a bug fixed. The note at its top says when it can be deleted | Used in place of PathPlanner's own |

### Everything else

| File or folder | What it's for |
|---|---|
| [`src/main/deploy/swerve/`](src/main/deploy/swerve) | The swerve settings. See [below](#swerve-settings) |
| [`src/main/deploy/pathplanner/`](src/main/deploy/pathplanner) | Autos, paths and PathPlanner's settings. See [Autos](#autos) |
| [`OpModeTest.java`](src/test/java/first/robot/OpModeTest.java) | Pretends to be the Driver Station and checks what drives the robot in each mode |
| [`ForwardDirectionTest.java`](src/test/java/first/robot/subsystems/swervedrive/ForwardDirectionTest.java) and [`RedAllianceTest.java`](src/test/java/first/robot/subsystems/swervedrive/RedAllianceTest.java) | Check that "forward" is right on blue and on red |
| [`RobotContainerTest.java`](src/test/java/first/robot/RobotContainerTest.java) | Builds the whole robot in simulation, so a typo in a settings file fails on a computer and not on the robot |
| [`.github/workflows/build.yml`](.github/workflows/build.yml) | The automatic check. GitHub builds the code and runs the tests on every pull request for `main`: green tick or red cross |
| [`build.gradle`](build.gradle) | How the code is built, and which WPILib version it uses |
| [`vendordeps/`](vendordeps) | One file for each outside library, with its version |
| [`.wpilib/wpilib_preferences.json`](.wpilib/wpilib_preferences.json) | Our team number, so deploying finds the right robot |
| `simgui*.json` | Where the windows go in the simulator |
| [`OPMODES - read me first.md`](<OPMODES - read me first.md>) | How the opmode version was made, what was tested and the PathPlanner numbers |

### The libraries

| Library | What we use it for |
|---|---|
| **WPILib** | The base of every FRC robot program |
| **YAGSL** | Reads the swerve settings files and sets up the motors and sensors |
| **YAMS** | Drives the swerve and keeps track of where the robot is |
| **PathPlanner** | Autos, and the X button |
| **PhotonVision** and **YALL** | PhotonVision finds the AprilTags. YALL throws out bad answers and passes on the good ones |
| **Phoenix 6** | Talks to the Kraken motors, the CANcoders and the Pigeon gyro |

REVLib, ReduxLib, StudicaLib and ThriftyLib are for other brands of motors and sensors. None of our own code uses them.

## Modes and buttons

`@Teleop(name = "Normal Driving")` at the top of an opmode is what puts it in the Driver Station. The life of an opmode is
explained at the top of [`CommandOpMode.java`](src/main/java/first/robot/opmodes/CommandOpMode.java).

The buttons are all in one place: `configureDriverBindings()` in
[`RobotContainer.java`](src/main/java/first/robot/RobotContainer.java). They only work in Normal Driving, because that's the
only opmode that asks for them. The [README](README.md#controls-normal-driving) lists what each one does.

- `onTrue(...)` does something once, when the button is pressed.
- `whileTrue(...)` does it for as long as the button is held.

When X or Y is let go, the sticks come back by themselves, because driving is the swerve's default command.

## Swerve settings

These are in [`src/main/deploy/swerve/base`](src/main/deploy/swerve/base). YAGSL reads them when the code starts. Notes can't
go inside these files, because JSON doesn't allow them, so they're explained here.

**[`swervedrive.json`](src/main/deploy/swerve/base/swervedrive.json)** lists the gyro and the four modules. Our gyro is a
Pigeon 2 with CAN ID 0.

**One file for each module:** [`frontleft`](src/main/deploy/swerve/base/modules/frontleft.json),
[`frontright`](src/main/deploy/swerve/base/modules/frontright.json),
[`backleft`](src/main/deploy/swerve/base/modules/backleft.json) and
[`backright`](src/main/deploy/swerve/base/modules/backright.json).

| Setting | What it means |
|---|---|
| `drive` | The motor that rolls the wheel: its type and CAN ID |
| `angle` | The motor that steers the wheel |
| `absoluteEncoder` | The CANcoder, the sensor that knows which way the wheel points even after a restart |
| `canbus` | Which set of CAN wires it's on. Empty means `can_s0` on the Systemcore |
| `inverted` | Whether a motor runs backward. Change it if a wheel rolls or steers the wrong way |
| `absoluteEncoderOffset` | What the CANcoder reads, in degrees, when the wheel points straight ahead. **All four are still 0, so they have to be measured** |
| `location` | Where the wheel is, in inches forward and left of the middle of the robot. Minus means behind or right |

**The dashboard can change `absoluteEncoderOffset` too**, under `Tuning/swerve/modules` (since YAMS 2026.12.18). It works in
every mode, not only Live Tuning, and the wheel uses the new number right away. So only change it with the robot disabled and
on blocks. The code forgets it when it restarts, so copy the number into the module's file.

The CAN IDs in the code right now. The real motors and sensors have to be set to the same numbers:

| Module | Drive motor | Steering motor | CANcoder |
|---|---|---|---|
| Front left | 1 | 2 | 3 |
| Front right | 4 | 5 | 6 |
| Back left | 7 | 8 | 9 |
| Back right | 10 | 11 | 12 |

**Files that all four modules share:**

| File | What's in it |
|---|---|
| [`physicalproperties.json`](src/main/deploy/swerve/base/modules/physicalproperties.json) | Gear ratios (6.82 for driving, 12.1 for steering) and the wheel size (4 inches). 6.82 is WCP's X2 gears with the 10 tooth motor gear. **Check that when the modules are built.** The [opmode notes](<OPMODES - read me first.md>) have the other motor gears. It doesn't set current limits, so YAGSL uses 40 amps for driving and 20 for steering |
| [`pidfproperties.json`](src/main/deploy/swerve/base/modules/pidfproperties.json) | How hard the motors push to reach the right speed and angle, on the real robot |
| [`pidfproperties_sim.json`](src/main/deploy/swerve/base/modules/pidfproperties_sim.json) | The same, but only in simulation. Changing this one doesn't change the real robot |

## Autos

Autos are made in the PathPlanner app, not in Java. Open this project's folder in the app, and it saves everything in
[`src/main/deploy/pathplanner`](src/main/deploy/pathplanner).

| File or folder | What it's for |
|---|---|
| `autos/` | One file for each auto. Each becomes a choice in the Driver Station. There's one now: New Auto |
| `paths/` | The lines the robot follows. New Auto uses New Path. No auto uses 1 Cycle yet |
| `settings.json` | Our robot's size, weight, gear ratio and top speed, so PathPlanner knows what the robot can do |
| `navgrid.json` | Where the field's obstacles are, for the X button. **It's still the 2025 field** |
| `SamplePath.path` and `generatedJSON/` | Leftovers. The robot code doesn't use them |

What happens when we run one:

1. `Robot.java` finds every file in `autos/` when the code starts, and adds it to the Driver Station.
2. Picking it loads it. If it's broken, you get an error then, and everything else still works.
3. Enabling starts it. New Auto first tells the robot "you are at the start of the path", so **put the robot in the right
   place first**.
4. PathPlanner tells the swerve where to go, and corrects it if it drifts off the line.
5. When it ends, the robot stands still.

Draw every path for the **blue** alliance. PathPlanner flips it when we're on red.

**The gear ratio and the wheel positions are in two places:** the swerve settings and PathPlanner's `settings.json`. They have
to match, or autos can end the moment they start. The swerve files use inches and PathPlanner uses meters (10 inches is 0.254
meters). The [opmode notes](<OPMODES - read me first.md>) have the numbers.

## Cameras

1. **PhotonVision** runs on its own small computer. It looks at the pictures and finds AprilTags.
2. **`PhotonVisionSubsystem`** gets the answers every loop. YALL throws out ones that can't be right, such as a spot off the
   field or a tag that's too far away.
3. What's left goes to the swerve, through `createVisionForwardingEstimator()`. The swerve mixes it with what the wheels and
   the gyro say.
4. The sticks and the autos both use that mixed answer. So if a camera's position in the code is wrong, driving gets worse too.

To run without cameras, comment out the `vision` line in `RobotContainer.java`.

**The code is set up for four Thriftiest Cams** (The Thrifty Bot, TTB-0370). The kind of camera in the code only changes the
pretend cameras in simulation. For the real ones, this is done in PhotonVision, not in our code:

- Give each camera its name: `frontRight`, `frontLeft`, `backRight` or `backLeft`. All four cameras are the same kind, so
  PhotonVision can only tell them apart by the USB port. Label the cables, and don't swap the ports.
- Calibrate each camera by itself, at the same resolution you'll use on the robot.

## Where do I change this?

| I want to change... | Go to |
|---|---|
| What a button does, or add one | `configureDriverBindings()` in `RobotContainer.java` |
| The sticks | `driveStream` in `RobotContainer.java` |
| The top driving speed | Add `.withMaximumLinearVelocity(MetersPerSecond.of(3))` to `driveStream`, with your number. Import `MetersPerSecond` at the top, like `Meters`. **Not** `MAX_SPEED` in `Constants.java` |
| The top turning speed | The same, with `.withMaximumAngularVelocity(RotationsPerSecond.of(0.5))` |
| How far a stick moves before it counts | `.withDeadband(0.05)` in `driveStream` |
| Where X and Y drive to | The two `new Pose2d(...)` lines in `configureDriverBindings()` |
| How fast X drives | `PATHFINDING_CONSTRAINTS` in `SwerveDriveSubsystem.java` |
| A motor's or sensor's CAN ID | That wheel's file in `deploy/swerve/base/modules` |
| Gear ratio or wheel positions | `deploy/swerve/base/modules` **and** PathPlanner's `settings.json` |
| Wheel size | `physicalproperties.json` (diameter in inches) **and** PathPlanner's `settings.json` (radius in meters) |
| A camera's name, position or kind | The top of `PhotonVisionSubsystem.java` |
| An auto, or add one | The PathPlanner app. It shows up in the Driver Station after the next deploy |
| Add another mode | Copy `NormalDriving.java`, rename the class, and change the name in `@Teleop(...)` |
| A new part, like an intake | Make a new subsystem file in `subsystems/`, then make one in `RobotContainer.java` next to `swerve` |

## When something doesn't work

Look here first.

| What's wrong | Check |
|---|---|
| **The sticks do nothing** | Is Normal Driving picked, and the robot enabled? Is the controller in slot 0 of the Driver Station? |
| **The code crashes when it starts** | Read the first error in the Driver Station. A typo in a settings file is a likely cause. The tests catch those: run `.\gradlew.bat build` |
| **One wheel points the wrong way** | That module's `absoluteEncoderOffset` |
| **One wheel rolls or steers backward** | `inverted` in that module's file |
| **A motor doesn't move at all** | Does its CAN ID in Phoenix Tuner X match the module's file? Is it on the right CAN bus? |
| **Forward isn't forward any more** | Turn the robot to face away from the driver and press Menu + View. If it keeps drifting, check the camera positions, then the gyro |
| **It drives backward on the red alliance** | Is the alliance color right in the Driver Station? Then use Menu + View. See [Which way is forward?](#which-way-is-forward) |
| **An auto isn't in the list** | Is its file in `deploy/pathplanner/autos`? Did you deploy after making it? |
| **An auto ends right away** | The gear ratio, wheel positions or top speed in PathPlanner's `settings.json`. See the [opmode notes](<OPMODES - read me first.md>) |
| **An auto goes to the wrong place** | Did the robot start where the path starts? Is the alliance color right in the Driver Station? |
| **The robot thinks it's somewhere else** | The camera names and positions. Try it with the cameras off to see if it's them |
| **A test fails** | Read its message. It says which part of the robot didn't act as planned |

## Known problems

These came from reading our code and the libraries' code. **Nothing has been tried on a real robot.** None of them are fixed
yet.

**On the red alliance**

1. **X and Y drive to a spot near the blue end**, even on red.

**On both alliances**

2. **These numbers are placeholders:** the size of the motor gear (we assume 10 teeth), the wheel positions, CANcoder offsets, camera
   names and positions, and the robot's weight.
3. **The brake timer does nothing.** `WHEEL_LOCK_TIME` was meant to release the brakes after 10 seconds, but that part was never
   written.
4. **The fields are from old games.** The X button's obstacle map (`navgrid.json`) is the 2025 field, and the simulated cameras
   use the 2026 one. The 2027 game comes out on January 9, 2027. Everything about where things are on the field has to be
   updated then.
5. **WPILib has a newer version.** We're on 2027 Alpha 8, and the first beta came out on December 19, 2026. The libraries have
   to move to it together, so plan it. Don't do it the night before an event.

**Not used right now, so don't be confused by them:** in `SwerveDriveSubsystem.java`, `sysIdModule()`, `getGyroRotation3d()`,
`getField2d()`, both `addVisionMeasurement()` methods, `createPoseEstimator()` and `updatePoseEstimator()`. In `Constants.java`,
everything except `WHEEL_LOCK_TIME`.
