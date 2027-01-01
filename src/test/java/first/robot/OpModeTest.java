package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.simulation.XboxControllerSim;

/**
 * Starts the whole robot in simulation, plays the part of the Driver Station, and checks which command has the drive in
 * each opmode. The commands are recognised by the names they are given in the code.
 *
 * <p>If you rename a command or an opmode, change the name here too, or a test will fail. If a test fails after another
 * kind of change, the message says which part of the robot didn't act as planned.
 *
 * <p>These tests check who is driving. They can't tell if the gear ratios, motor directions or camera positions are right.
 * Only the real robot can.
 */
class OpModeTest
{

  private static Robot             robot;
  private static Thread            robotThread;
  private static XboxControllerSim controller;
  /** The names of the commands that have started since this was last cleared. */
  private static final List<String> startedCommands = new CopyOnWriteArrayList<>();

  @BeforeAll
  static void startRobot()
  {
    HAL.initialize();
    SimHooks.pauseTiming();
    DriverStationSim.resetData();
    controller = new XboxControllerSim(0);
    robot = new Robot();
    CommandScheduler.getInstance().onCommandInitialize(command -> startedCommands.add(command.getName()));
    robotThread = new Thread(robot::startCompetition);
    robotThread.start();
    SimHooks.waitForProgramStart();
  }

  @AfterAll
  static void stopRobot() throws InterruptedException
  {
    robot.endCompetition();
    robotThread.join();
    robot.close();
    SimHooks.resumeTiming();
  }

  /** Pretend to be the Driver Station. An empty name means that no opmode is selected. */
  private static void driverStation(RobotMode mode, String opMode, boolean enabled)
  {
    long id = opMode.isEmpty() ? 0 : Arrays.stream(DriverStationSim.getOpModeOptions())
                                           .filter(o -> o.getMode() == mode && o.name.equals(opMode))
                                           .findFirst().orElseThrow().id;
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setOpMode(id);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    loops(5);
  }

  /** Let the robot code run this many times. Each loop is 20 ms of pretend time, so the tests go faster than real life. */
  private static void loops(int count)
  {
    for (int i = 0; i < count; i++)
    {
      SimHooks.stepTiming(0.02);
    }
  }

  /** Y is used because its command runs for as long as it is held. X stops by itself when it arrives. */
  private static void pressY(boolean pressed)
  {
    controller.setYButton(pressed);
    controller.notifyNewData();
    DriverStationSim.notifyNewData();
    loops(3);
  }

  /** The name of the command that has the drive right now. */
  private static String driveCommand()
  {
    Command command = CommandScheduler.getInstance().requiring(robot.getContainer().getSwerve());
    return command == null ? "nothing" : command.getName();
  }

  @Test
  void driverStationListsEveryOpMode()
  {
    List<String> names = Arrays.stream(DriverStationSim.getOpModeOptions())
                               .map((OpModeOption o) -> o.getMode() + ": " + o.name).toList();
    assertTrue(names.contains(RobotMode.TELEOPERATED + ": Normal Driving"), names.toString());
    assertTrue(names.contains(RobotMode.AUTONOMOUS + ": Do Nothing"), names.toString());
    assertTrue(names.contains(RobotMode.UTILITY + ": Live Tuning"), names.toString());
    for (String autoName : robot.getContainer().getAutoNames())
    {
      assertTrue(names.contains(RobotMode.AUTONOMOUS + ": " + autoName), names.toString());
    }
  }

  @Test
  void robotStandsStillWithNoOpMode()
  {
    driverStation(RobotMode.TELEOPERATED, "", false);
    driverStation(RobotMode.TELEOPERATED, "", true);
    assertEquals("Hold Still", driveCommand());
    pressY(true);
    assertEquals("Hold Still", driveCommand(), "buttons must do nothing without an opmode");
    pressY(false);
    driverStation(RobotMode.TELEOPERATED, "", false);
    assertEquals("nothing", driveCommand());
  }

  @Test
  void sticksDriveOnlyInNormalDriving()
  {
    driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);
    assertEquals("nothing", driveCommand(), "nothing runs while disabled");
    driverStation(RobotMode.TELEOPERATED, "Normal Driving", true);
    assertEquals("Drive Field Relative", driveCommand());

    pressY(true);
    assertFalse(driveCommand().equals("Drive Field Relative"), "Y takes over the drive");
    pressY(false);
    assertEquals("Drive Field Relative", driveCommand(), "the sticks come back after Y");

    driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);
    assertEquals("nothing", driveCommand());

    // A button that is already held when the robot is enabled is not a new press.
    pressY(true);
    driverStation(RobotMode.TELEOPERATED, "Normal Driving", true);
    assertEquals("Drive Field Relative", driveCommand());
    pressY(false);
    driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);
  }

  @Test
  void autoRunsThenStops()
  {
    for (String autoName : robot.getContainer().getAutoNames())
    {
      driverStation(RobotMode.AUTONOMOUS, autoName, false);
      startedCommands.clear();
      driverStation(RobotMode.AUTONOMOUS, autoName, true);
      assertTrue(startedCommands.contains(autoName), "started: " + startedCommands);

      // Buttons belong to Normal Driving, so they can't interrupt an auto.
      startedCommands.clear();
      pressY(true);
      assertFalse(startedCommands.contains("Drive to Pose"), "started: " + startedCommands);
      pressY(false);

      // Straight into teleop, with no disable in between: the auto has to let go of the drive.
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", true);
      assertEquals("Drive Field Relative", driveCommand());
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);

      // Let the auto run to its end, for up to 20 seconds of robot time.
      driverStation(RobotMode.AUTONOMOUS, autoName, false);
      driverStation(RobotMode.AUTONOMOUS, autoName, true);
      for (int i = 0; i < 1000 && driveCommand().equals(autoName); i++)
      {
        loops(1);
      }
      loops(2);
      assertEquals("Hold Still", driveCommand(), "the robot stands still after the auto");
      driverStation(RobotMode.AUTONOMOUS, autoName, false);
    }
  }

  /** How many degrees the robot's heading is away from this one. The pretend cameras can nudge it, so allow for that. */
  private static double degreesAwayFrom(double degrees)
  {
    return Math.abs(robot.getContainer().getSwerve().getHeading().minus(Rotation2d.fromDegrees(degrees)).getDegrees());
  }

  @Test
  void menuAndViewResetForwardOnBothAlliances()
  {
    for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.RED_1, AllianceStationID.BLUE_1})
    {
      DriverStationSim.setAllianceStationId(station);
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", true);
      robot.getContainer().getSwerve().resetOdometry(new Pose2d(5, 4, Rotation2d.fromDegrees(77)));
      controller.setMenuButton(true);
      controller.setViewButton(true);
      controller.notifyNewData();
      DriverStationSim.notifyNewData();
      loops(3);
      controller.setMenuButton(false);
      controller.setViewButton(false);
      controller.notifyNewData();
      DriverStationSim.notifyNewData();
      loops(3);
      assertTrue(degreesAwayFrom(station == AllianceStationID.RED_1 ? 180 : 0) < 45, "away from the driver on " + station);
      assertEquals("Drive Field Relative", driveCommand(), "the sticks come back afterwards");
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);
    }
  }

  /** Before a match the robot is disabled, and that's when Menu + View is needed most. It must not move anything. */
  @Test
  void menuAndViewWorkWhileDisabledOnBothAlliances()
  {
    SwerveDriveSubsystem swerve = robot.getContainer().getSwerve();
    for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.RED_1, AllianceStationID.BLUE_1})
    {
      DriverStationSim.setAllianceStationId(station);
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);
      double away = station == AllianceStationID.RED_1 ? 180 : 0;
      swerve.resetOdometry(new Pose2d(5, 4, Rotation2d.fromDegrees(away + 100)));
      loops(3);
      assertTrue(degreesAwayFrom(away) > 55, "starts out wrong on " + station);

      startedCommands.clear();
      controller.setMenuButton(true);
      controller.setViewButton(true);
      controller.notifyNewData();
      DriverStationSim.notifyNewData();
      for (int i = 0; i < 25; i++)
      {
        loops(1);
        assertWheelsStill("on " + station);
      }
      controller.setMenuButton(false);
      controller.setViewButton(false);
      controller.notifyNewData();
      DriverStationSim.notifyNewData();
      loops(3);
      assertTrue(degreesAwayFrom(away) < 45, "away from the driver while still disabled on " + station);
      assertEquals("nothing", driveCommand(), "nothing keeps the drive afterwards");
      assertEquals(List.of("Reset Forward"), startedCommands, "only the reset ran");

      // The other buttons still do nothing while disabled.
      startedCommands.clear();
      pressY(true);
      pressY(false);
      assertEquals(List.of(), startedCommands, "Y must do nothing while disabled");

      // Nothing was saved up for later: enabling the robot starts the sticks and nothing else.
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", true);
      assertEquals("Drive Field Relative", driveCommand());
      assertWheelsStill("on " + station);
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);
    }
  }

  /** No wheel has been told to move, and none of them is rolling or steering. Read from what the swerve sends the dashboard. */
  private static void assertWheelsStill(String when)
  {
    NetworkTable table = NetworkTableInstance.getDefault().getTable("Mechanisms/swerve");
    SwerveModuleVelocity[] told = table.getStructArrayTopic("states/desired", SwerveModuleVelocity.struct)
                                       .getEntry(new SwerveModuleVelocity[0]).get();
    assertEquals(4, told.length, "all four wheels are on the dashboard");
    for (SwerveModuleVelocity wheel : told)
    {
      assertEquals(0, wheel.velocity, 0.001, "told to move " + when);
    }
    for (String module : List.of("frontleft", "frontright", "backleft", "backright"))
    {
      for (String motor : List.of("drive", "azimuth"))
      {
        double speed = table.getEntry("modules/" + module + "/" + motor + "/mechanism/velocity").getDouble(Double.NaN);
        assertEquals(0, speed, 0.001, module + " " + motor + " is turning " + when);
      }
    }
  }

  @Test
  void teleopKeepsTheHeadingFromAnAuto()
  {
    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
    for (String autoName : robot.getContainer().getAutoNames())
    {
      driverStation(RobotMode.AUTONOMOUS, autoName, false);
      driverStation(RobotMode.AUTONOMOUS, autoName, true);
      loops(20);
      driverStation(RobotMode.AUTONOMOUS, autoName, false);
      loops(20);
      double afterAuto = robot.getContainer().getSwerve().getHeading().getDegrees();
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", true);
      assertTrue(degreesAwayFrom(afterAuto) < 45, "teleop changed the heading that " + autoName + " left");
      driverStation(RobotMode.TELEOPERATED, "Normal Driving", false);
    }
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
  }

  @Test
  void doNothingAndLiveTuningKeepTheSticksOff()
  {
    driverStation(RobotMode.AUTONOMOUS, "Do Nothing", true);
    assertEquals("Hold Still", driveCommand());
    driverStation(RobotMode.AUTONOMOUS, "Do Nothing", false);

    driverStation(RobotMode.UTILITY, "Live Tuning", true);
    assertEquals("Live Tuning", driveCommand());
    driverStation(RobotMode.UTILITY, "Live Tuning", false);
    assertEquals("nothing", driveCommand());
  }
}
