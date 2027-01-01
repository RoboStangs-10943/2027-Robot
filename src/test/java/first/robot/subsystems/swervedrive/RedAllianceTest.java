package first.robot.subsystems.swervedrive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.MethodOrderer;
import org.junit.jupiter.api.Order;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestMethodOrder;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import yams.commands2.swerve.SwerveInputStream;

/**
 * Checks on the whole drive, in simulation, that pushing a stick forward means away from the driver on both alliances: the
 * left stick, and the right stick after pressing A. It uses the swerve without the cameras, because the pretend cameras would find the real heading by themselves.
 */
@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
class RedAllianceTest
{

  // Each motor can only be made once in a program, so every test here shares one swerve.
  private static SwerveDriveSubsystem swerve;
  /** False until the first test has used the swerve exactly as it is when the code starts. */
  private static boolean              used = false;

  @BeforeAll
  static void startCode()
  {
    HAL.initialize();
    SimHooks.pauseTiming();
    DriverStationSim.resetData();
    swerve = new SwerveDriveSubsystem();
  }

  /** Before each test: no alliance yet, and a heading that only means "away from the driver", like when the code starts. */
  @BeforeEach
  void backToTheStart()
  {
    if (used)
    {
      swerve.resetOdometry(new Pose2d(3, 3, Rotation2d.ZERO));
      alliance(AllianceStationID.BLUE_1, true);
      CommandScheduler.getInstance().schedule(swerve.resetForward());
      loops(2);
    }
    used = true;
    alliance(AllianceStationID.UNKNOWN, false);
    assertHeading(0, "the start of every test");
  }

  @AfterAll
  static void stopCode()
  {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  /** Pretend to be the Driver Station. */
  private void alliance(AllianceStationID station, boolean enabled)
  {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    loops(5);
  }

  private static void loops(int count)
  {
    for (int i = 0; i < count; i++)
    {
      SimHooks.stepTiming(0.02);
      CommandScheduler.getInstance().run();
    }
  }

  private void assertHeading(double degrees, String why)
  {
    assertEquals(0, swerve.getHeading().minus(Rotation2d.fromDegrees(degrees)).getDegrees(), 1, why);
  }

  /** Push the left stick forward. The robot must be told to go the way its front points, because it faces away from us. */
  private void assertStickForwardDrivesForward(AllianceStationID station)
  {
    alliance(station, true);
    ChassisVelocities speed = swerve.getAngularVelocityStream(() -> 0.5, () -> 0, () -> 0)
                                    .withAllianceRelativeControl().get().toRobotRelative(swerve.getHeading());
    assertTrue(speed.vx > 0.5, "told to drive forward, not backward: " + speed);
    assertEquals(0, speed.vy, 0.1, "and not sideways: " + speed);
  }

  /**
   * The sticks as they are after pressing A, when the right stick points the robot. Set up the same way as driveStream in
   * RobotContainer. The right stick is pushed all the way forward.
   */
  private SwerveInputStream rightStickForwardAfterA(double leftStickForward)
  {
    return swerve.getAngularVelocityStream(() -> leftStickForward, () -> 0, () -> 0)
                 .withControllerHeadingAxis(() -> 0, () -> 1)
                 .withHeadingControl(() -> true)
                 .withDeadband(0.05)
                 .withAllianceRelativeControl();
  }

  /** Let a camera say this many times that the robot faces this way. The smaller "unsure" is, the more it's trusted. */
  private void camera(double degrees, double unsure, int times)
  {
    SwerveDrivePoseEstimator camera = swerve.createVisionForwardingEstimator();
    for (int i = 0; i < times; i++)
    {
      camera.addVisionMeasurement(new Pose2d(3, 3, Rotation2d.fromDegrees(degrees)), Timer.getTimestamp(),
                                  VecBuilder.fill(unsure, unsure, unsure));
      loops(1);
    }
  }

  @Test
  void startUpOnBlue()
  {
    alliance(AllianceStationID.BLUE_1, false);
    assertHeading(0, "facing away from the blue driver");
    assertStickForwardDrivesForward(AllianceStationID.BLUE_1);
  }

  // This one goes first, so it checks a real start-up and not backToTheStart().
  @Test
  @Order(1)
  void startUpOnRed()
  {
    alliance(AllianceStationID.RED_1, false);
    assertHeading(180, "facing away from the red driver");
    assertStickForwardDrivesForward(AllianceStationID.RED_1);
  }

  @Test
  void allianceArrivesLate()
  {
    loops(200);
    assertHeading(0, "no alliance yet");
    alliance(AllianceStationID.RED_2, true);
    assertHeading(180, "red arrived, even though the robot is already enabled");
    assertStickForwardDrivesForward(AllianceStationID.RED_2);
  }

  @Test
  void anAutoHeadingIsKept()
  {
    alliance(AllianceStationID.RED_1, false);
    // This is what PathPlanner calls at the start of an auto.
    swerve.resetOdometry(new Pose2d(14, 5, Rotation2d.fromDegrees(120)));
    loops(5);
    assertHeading(120, "set by the auto");
    alliance(AllianceStationID.RED_1, true);
    assertHeading(120, "teleop starts after the auto");
    alliance(AllianceStationID.BLUE_1, true);
    assertHeading(120, "even if the alliance changes");
  }

  @Test
  void aCameraHeadingIsKept()
  {
    camera(20, 0.01, 50);
    assertHeading(20, "the camera corrected it");
    alliance(AllianceStationID.RED_1, false);
    assertHeading(20, "the alliance arrives after the camera");
  }

  @Test
  void oneQuickLookAtATagDoesNotCount()
  {
    camera(180, 8, 1);
    alliance(AllianceStationID.RED_1, false);
    assertEquals(180, Math.abs(swerve.getHeading().getDegrees()), 5, "still turned around for red");
  }

  @Test
  void menuAndViewOnBothAlliances()
  {
    for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.BLUE_3, AllianceStationID.RED_3})
    {
      swerve.resetOdometry(new Pose2d(5, 4, Rotation2d.fromDegrees(77)));   // the wrong way, as if a camera broke
      alliance(station, true);
      CommandScheduler.getInstance().schedule(swerve.resetForward());
      loops(2);
      assertHeading(station == AllianceStationID.RED_3 ? 180 : 0, "facing away from the driver on " + station);
      assertEquals(5, swerve.getPose().getX(), 0.05, "the place on the field stays the same");
      assertEquals(4, swerve.getPose().getY(), 0.05, "the place on the field stays the same");
      assertStickForwardDrivesForward(station);
    }
  }

  // After pressing A, pushing the right stick forward must turn the robot to face away from the driver. YAMS 2026.12.03 got
  // this backward on red, so this test fails if we ever go back to it.
  @Test
  void rightStickForwardAfterAOnBothAlliances()
  {
    for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.BLUE_2, AllianceStationID.RED_2})
    {
      double away = station == AllianceStationID.RED_2 ? 180 : 0;
      alliance(station, true);
      swerve.resetOdometry(new Pose2d(5, 4, Rotation2d.fromDegrees(away + 40)));
      loops(2);
      CommandScheduler.getInstance().schedule(swerve.driveFieldRelative(rightStickForwardAfterA(0)));
      loops(200);
      CommandScheduler.getInstance().cancelAll();
      assertEquals(0, swerve.getHeading().minus(Rotation2d.fromDegrees(away)).getDegrees(), 5,
                   "turned to face away from the driver on " + station);
    }
  }

  @Test
  void leftStickStillWorksAfterAOnBothAlliances()
  {
    for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.BLUE_2, AllianceStationID.RED_2})
    {
      alliance(station, true);
      swerve.resetOdometry(new Pose2d(5, 4, Rotation2d.fromDegrees(station == AllianceStationID.RED_2 ? 180 : 0)));
      loops(2);
      ChassisVelocities speed = rightStickForwardAfterA(0.5).get().toRobotRelative(swerve.getHeading());
      assertTrue(speed.vx > 0.5, "told to drive forward, not backward, on " + station + ": " + speed);
      assertEquals(0, speed.vy, 0.1, "and not sideways on " + station + ": " + speed);
    }
  }
}
