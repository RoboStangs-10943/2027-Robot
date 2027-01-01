# RoboStangs 2027 robot code

This is the robot code for **FRC Team 10943, the WJH RoboStangs**, from West Jones High School in Laurel, Mississippi.
Find out more about us at [westjonesrobotics.org](https://westjonesrobotics.org).

> **This code has never run on a real robot.** It has only been partly tested in simulation. Several numbers are still
> placeholders, so read [Before it runs on a robot](#before-it-runs-on-a-robot) first.

## What it does

The code drives a **swerve** robot. Each of the four wheels can steer by itself, so the robot can move in any direction while
it turns. So far it only drives. There's no code yet for picking up or scoring game pieces, because the 2027 game comes out
on January 9, 2027.

- **Driving:** one Xbox controller drives the robot. Pushing the stick away from you drives away from you, whichever way the
  robot is facing. (There are still [known problems on the red alliance](<CODE GUIDE.md#known-problems>).)
- **Autonomous:** the robot can follow paths drawn in PathPlanner without a driver.
- **Cameras:** four cameras look for AprilTags (square markers on the field) to help the robot work out where it is.

## What to pick in the Driver Station

| Mode | Name | What it does |
|---|---|---|
| Autonomous | Do Nothing | Stands still |
| Autonomous | New Auto | Follows a path made in PathPlanner, then stands still |
| Teleop | Normal Driving | Drives with the Xbox controller |
| Utility | Live Tuning | Leaves the drive free so its settings can be tuned from a dashboard |

New autos made in PathPlanner show up in the list by themselves after the next deploy.

## Controls (Normal Driving)

| Input | What it does |
|---|---|
| Left stick | Move |
| Right stick | Turn |
| A | Switch how the right stick turns the robot: spin it, or point it the way it should face |
| X (hold) | Drive to a set point on the field, planning a path around obstacles. The point is measured from the blue end |
| Y (hold) | Drive straight to the same point. It doesn't steer around anything |
| Menu + View | Reset which way is forward. First turn the robot to face away from you. It works the same on both alliances, and before the robot is enabled too |

**X and Y move the robot by themselves**, so keep everyone clear.

## Where things are

**New to the code? Read [`CODE GUIDE.md`](<CODE GUIDE.md>).** It explains what every file does, how they link up, where to
change things and where to look when something doesn't work. The code files also have notes inside them.

| Folder or file | What's in it |
|---|---|
| `src/main/java/first/robot/RobotContainer.java` | The controls. A good place to start reading |
| `src/main/java/first/robot/opmodes/` | One file for each kind of mode in the Driver Station |
| `src/main/java/first/robot/subsystems/swervedrive/` | The swerve drive |
| `src/main/java/first/robot/subsystems/vision/` | The cameras: their names and where they sit on the robot |
| `src/main/deploy/swerve/` | Swerve settings: motor and sensor ID numbers, gear ratios and wheel positions |
| `src/main/deploy/pathplanner/` | Autos, paths and PathPlanner's settings |
| `src/test/` | Tests that run on a computer, without a robot |
| `vendordeps/` | The outside libraries the code uses |
| [`OPMODES - read me first.md`](<OPMODES - read me first.md>) | The detailed notes: how the modes work, what was tested and what wasn't |

## Before it runs on a robot

These need the real robot's numbers:

- Gear ratios, wheel positions and CANcoder offsets, in `src/main/deploy/swerve/`
- The robot's weight and top speed, in `src/main/deploy/pathplanner/settings.json`
- Camera names and positions, in `PhotonVisionSubsystem.java`

**For the first test, put the robot on blocks with its wheels off the ground, and have someone ready to disable it.** Do the
same any time a change could make something move.

## Build it

As of December 28, 2026, this uses **WPILib 2027 Alpha 8** with Java and the Commands v2 framework, for the Systemcore
controller. It won't build with the 2026 version of WPILib.

1. Copy the project somewhere **outside Google Drive**, because syncing can break builds.
2. Open the folder in the WPILib 2027 Alpha 8 version of VS Code, with the internet on. The first build downloads the
   libraries.
3. In the terminal, run `.\gradlew.bat build`. This also runs the tests.
4. To try it without a robot, run `.\gradlew.bat simulateJava`.

## Live tuning

The Live Tuning mode lets you change the swerve's settings from a dashboard while the code runs. **It can move the robot**, so
use simulation or keep the wheels off the ground. The new values aren't saved, so copy the good ones back into the code's
settings. The [YAGSL website](https://yagsl.yassrobotics.com) has the full guide.

## Changing the code

Nobody changes `main` directly. Make a branch, open a pull request, and wait for a review. Never put passwords or keys in
the code, because anyone can see this repository.

## Thanks

This project started from the YAGSL Commands v2 example. It uses [WPILib](https://docs.wpilib.org/en/2027/),
[YAGSL](https://yagsl.yassrobotics.com), YAMS, [PathPlanner](https://pathplanner.dev) and
[PhotonVision](https://docs.photonvision.org).
