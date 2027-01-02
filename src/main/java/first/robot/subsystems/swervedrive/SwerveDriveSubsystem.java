package first.robot.subsystems.swervedrive;


import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.hardware.Pigeon2;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;

import java.io.File;
import java.io.IOException;
import java.util.function.DoubleSupplier;

import org.json.simple.parser.ParseException;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Filesystem;
import org.wpilib.driverstation.internal.DriverStationBackend;

import swervelib.commands2.SwerveParser;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.commands2.swerve.SwerveInputStream;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * The swerve drive: four wheels that can each drive and steer. Everything that moves the robot goes through this file.
 *
 * <p><b>Which library does what:</b>
 * <ul>
 *   <li><b>YAGSL</b> reads the settings files in {@code deploy/swerve/base} and sets up the motors and sensors.</li>
 *   <li><b>YAMS</b> does the driving. It turns "move this way at this speed" into a speed and an angle for each wheel,
 *   and keeps track of where the robot is.</li>
 *   <li><b>PathPlanner</b> follows the paths we draw, and plans the X button's path.</li>
 * </ul>
 * This file mostly passes requests on to them, so many methods are one line.
 *
 * <p><b>How it links up:</b> RobotContainer makes this. The sticks, the buttons, the autos and the cameras all use it. Only
 * one command can have it at a time, so two things can never drive the robot at once.
 *
 * <p><b>Words you need:</b> a <b>pose</b> is where the robot is (x and y in meters) and which way it faces.
 * <b>Odometry</b> is working that out from how far the wheels have turned and what the gyro says. It drifts a little over
 * time, which is why the cameras correct it. <b>Field relative</b> means "forward" is always the same way on the field,
 * whichever way the robot is facing.
 */
public class SwerveDriveSubsystem extends SubsystemBase
{

  /**
   * Constraints used when pathfinding to a point with PathPlanner, matching the defaults configured in the
   * PathPlanner GUI settings.
   *
   * <p>In order: top speed (m/s), how fast it speeds up (m/s each second), top turning speed (degrees/s), and how fast the
   * turning speeds up. These are only for the X button. Each auto path has its own limits, set in PathPlanner.
   */
  private static final PathConstraints PATHFINDING_CONSTRAINTS = new PathConstraints(
      MetersPerSecond.of(3.0), MetersPerSecondPerSecond.of(3.0),
      DegreesPerSecond.of(540), DegreesPerSecondPerSecond.of(720));

  // Dimensions used by the project's current PathPlanner field map (meters).
  // Update these when the official 2027 field dimensions are added to the project.
  private static final double FIELD_LENGTH_METERS = 16.54;
  private static final double FIELD_WIDTH_METERS = 8.07;

  // The YAMS swerve that does the real work.
  private SwerveDrive                   drive;
  // The sensor that knows which way the robot is turned.
  private Pigeon2                       gyro;
  // Keeps "forward" pointing away from the driver on both alliances.
  private final ForwardDirection        forward = new ForwardDirection();

  /**
   * Sets up the whole swerve. Runs once, when the code starts. If a settings file is missing or has a typo, it fails here.
   */
  public SwerveDriveSubsystem()
  {
    // PIDController(P, I, D) is how the robot gets to a target. P is the main one: the further away it is, the harder it
    // pushes. Too low is slow and stops short. Too high overshoots and shakes. The translation one is for the Y button.
    // The rotation one is for Y and for pointing with the right stick after pressing A. PathPlanner has its own, below.
    //  
    // The starting pose comes from the Driver Station station number and alliance. If the Driver Station
    // data is not available yet, it defaults to station 3 on blue; periodic() corrects the heading when
    // the alliance arrives. Telemetry is what we can watch on a dashboard. HIGH sends the most.
    var cfg = new SwerveDriveConfig()
        .withStartingPose(getStartingPose())
        .withSubsystem(this)
        .withTranslationController(new PIDController(4, 0, 0))
        // YAMS stops any module asked for less than 0.1 m/s (its default module velocity deadband), so a weak
        // rotation gain leaves heading control and driveToPoseYAMS short of their target. At kP = 3 that dead zone
        // is about 5 degrees, with the wheels 10 inches forward and 10 inches out from the middle.
        .withRotationController(new PIDController(3, 0, 0))
        .withTelemetry("swerve", TelemetryVerbosity.HIGH);

    // The files in src/main/deploy get copied onto the robot, and this finds them there. CODE GUIDE.md explains each one.
    File swerveDirectory = new File(Filesystem.getDeployDirectory(), "swerve/base");
    drive = SwerveParser.createSwerveDrive(swerveDirectory, cfg);
    // The gyro YAGSL created, for reading the Pigeon2 directly.
    gyro = (Pigeon2) drive.getGyro().orElseThrow();

    configurePathPlanner();
  }

  /**
   * Configure {@link AutoBuilder} to {@link SwerveDrive} so that {@link Command}s built from PathPlanner paths and
   * autos can drive this subsystem.
   *
   * <p>In order, PathPlanner is told: where the robot is, how to say "you are here", how fast it's going, how to drive it,
   * how to correct itself when it's off the path, our robot's size and weight (from deploy/pathplanner/settings.json, which
   * the PathPlanner app writes), whether to flip paths for the red alliance, and that it needs this subsystem.
   *
   * <p>We draw every path for the blue alliance. PathPlanner flips it when we're on red.
   */
  private void configurePathPlanner()
  {
    RobotConfig config;
    try
    {
      config = RobotConfig.fromGUISettings();
    } catch (IOException | ParseException e)
    {
      // Stop here with a clear message. Without these settings, no auto could run.
      throw new RuntimeException("Failed to load PathPlanner GUI settings", e);
    }

    AutoBuilder.configure(
        drive::getPose,
        this::resetOdometry,
        drive::getRobotRelativeSpeed,
        (speeds, feedforwards) -> drive.setRobotRelativeChassisSpeeds(speeds, feedforwards.linearForces()),
        new PPHolonomicDriveController(new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
        config,
        () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
        this
    );
  }

  /**
   * Drive to the given pose with PathPlanner's on-the-fly pathfinding, which plans a path around the field's obstacles
   * (from {@code deploy/pathplanner/navgrid.json}) and follows it with the {@link PPHolonomicDriveController}
   * configured in {@link #configurePathPlanner()}. The robot comes to a stop at the pose. This is the X button.
   *
   * <p>The pose isn't flipped for the red alliance. AutoBuilder.pathfindToPoseFlipped() is the one that does that.
   *
   * @param pose {@link Pose2d} to drive to. Field relative, blue-origin where 0deg is facing towards RED alliance.
   * @return {@link Command} that pathfinds to the pose, ending when it arrives.
   */
  public Command driveToPose(Pose2d pose)
  {
    return AutoBuilder.pathfindToPose(pose, PATHFINDING_CONSTRAINTS, MetersPerSecond.of(0));
  }

  /**
   * Drive straight to the given pose with YAMS' {@link SwerveDrive#driveToPose(Pose2d)}, using the translation and
   * rotation PID controllers from the {@link SwerveDriveConfig}. No path planning, so nothing steers it around
   * obstacles; it runs until canceled. This is the Y button. It isn't flipped for the red alliance either.
   *
   * @param pose {@link Pose2d} to drive to. Field relative, blue-origin where 0deg is facing towards RED alliance.
   * @return {@link Command} that drives to the pose.
   */
  public Command driveToPoseYAMS(Pose2d pose)
  {
    return drive.driveToPose(pose);
  }

  // ---- Added for opmodes: two ways to make the robot stand still ----

  /**
   * Tell every wheel to stop, once. The motors remember the last speed they were given, so this wipes out an old speed
   * (for example from an auto that was cut short) before the robot can be enabled again.
   */
  public void stop()
  {
    drive.stop();
  }

  /**
   * Keep telling the wheels to stop until another command needs the drive. {@link first.robot.RobotContainer} makes
   * this the default command, so standing still is what the robot does unless an opmode asks for something else.
   *
   * @return {@link Command} that holds the robot still.
   */
  public Command holdStill()
  {
    return run(drive::stop).withName("Hold Still");
  }

  /**
   * Tell the robot "you're facing away from the driver right now", so the way it faces becomes "forward" on the sticks. This
   * is Menu + View, and it's the backup if a camera breaks. It works the same on both alliances: the heading becomes 0
   * degrees on blue and 180 degrees on red. The gyro is not changed, and neither is where the robot is on the field.
   *
   * <p>It also works while the robot is disabled, because that's when you line it up before a match. WPILib normally skips
   * every command while disabled, and ignoringDisable(true) lets this one through. That's safe here because it only changes
   * a number. <b>Don't add ignoringDisable to a command that moves something.</b>
   *
   * @return {@link Command} that resets the heading.
   */
  public Command resetForward()
  {
    return Commands.runOnce(() -> setHeading(forward.facingAwayFromDriver(MatchState.getAlliance())), this)
                   .ignoringDisable(true)
                   .withName("Reset Forward");
  }

  /** Change which way the robot thinks it faces, and keep where it thinks it is. */
  private void setHeading(Rotation2d heading)
  {
    drive.resetOdometry(new Pose2d(drive.getPose().getTranslation(), heading));
  }

  /**
   * Make a stream that turns stick positions into robot speeds. "Stream" just means it's asked again every loop.
   * RobotContainer makes one, called driveStream, and adds the deadband and the A button's heading control to it.
   *
   * @param x   Away from the driver, from -1 to 1.
   * @param y   Left, from -1 to 1.
   * @param rot Turning, from -1 to 1. Plus is counterclockwise.
   * @return The stream, ready for {@link #driveFieldRelative(SwerveInputStream)}.
   */
  public SwerveInputStream getAngularVelocityStream(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rot)
  {
    return SwerveInputStream.of(drive, x, y, rot);
  }

  /**
   * Get the current heading of the robot, as reported by odometry. Field relative driving uses it, and vision
   * measurements correct it.
   *
   * @return {@link Rotation2d} of the robot's heading.
   */
  public Rotation2d getHeading()
  {
    return drive.getRotation();
  }

  /**
   * Choose the initial pose from the Driver Station station number. Station presets are defined in
   * blue-origin field coordinates; red positions are mirrored across both field axes. If the Driver
   * Station has not reported a station number or alliance yet, defaults to station 3 and blue.
   */
  public Pose2d getStartingPose()
  {
    int location = DriverStationBackend.getLocation().orElse(3);
    Pose2d bluePose = switch (location)
    {
      case 1 -> new Pose2d(4.42, 0.67, Rotation2d.ZERO);
      case 2 -> new Pose2d(3.5, 4.03, Rotation2d.ZERO);
      default -> new Pose2d(4.42, 7.41, Rotation2d.ZERO);
    };

    var alliance = MatchState.getAlliance();
    boolean isRed = alliance.orElse(Alliance.BLUE) == Alliance.RED;
    // Also records the alliance in ForwardDirection, so periodic() won't flip a red pose twice.
    Rotation2d heading = forward.facingAwayFromDriver(alliance);

    if (isRed)
    {
      return new Pose2d(
          FIELD_LENGTH_METERS - bluePose.getX(),
          FIELD_WIDTH_METERS - bluePose.getY(),
          heading);
    }
    return new Pose2d(bluePose.getTranslation(), heading);
  }

  /**
   * Get the gyro's full 3 axis orientation (roll, pitch, and yaw) as a {@link Rotation3d}.
   * <p>
   * {@link SwerveDrive#getGyroRotation3d()} already reports the robot's attitude, but yaw is the only axis MegaTag2
   * pose estimation actually requires. This subsystem reads the raw {@link Pigeon2} device (via
   * {@link SwerveDrive#getGyro()}, see "How to access raw hardware devices" in the docs) to show how
   * to get at the IMU directly, e.g. for its roll and pitch rates. That's a
   * nice to have here, not a requirement. Any gyro that only reports yaw (NavX, ADIS16470, ADXRS450, or otherwise)
   * still works fine for MegaTag2, and feeding it real roll and pitch could help or hurt the resulting pose
   * depending on your camera mount and how noisy that data is, so don't treat it as free accuracy.
   *
   * <p>Nothing uses this right now. It came with the example project. MegaTag2 is a Limelight feature.
   *
   * @return {@link Rotation3d} of the gyro.
   */
  public Rotation3d getGyroRotation3d()
  {
    if (RobotBase.isSimulation())
    {
      // Only required if you cant simulate the gyro's orientation.'
      return new Rotation3d(0, 0, drive.getSimPose().getRotation().getRadians());
    }
    return gyro.getRotation3d();
  }

  // Switched off: this was for a Limelight camera in the YAGSL example project, and we don't have that code. The four cameras
  // we do use don't need it. It's kept in case we add a Limelight, but it can't just be switched back on: YALL 1.0.0, the
  // version we have, no longer has AngularVelocity3d.
//  /**
//   * Get the robot's full 3 axis angular velocity (roll, pitch, and yaw rates), read directly off the raw
//   * {@link Pigeon2} device obtained via {@link SwerveDrive#getGyro()}. As with
//   * {@link #getGyroRotation3d()}, only the yaw rate is required for MegaTag2. The roll and pitch rates are extra
//   * accuracy this subsystem happens to have available because it grabbed the raw gyro, not something every robot
//   * needs to supply.
//   *
//   * @return {@link AngularVelocity3d} of the gyro's roll, pitch, and yaw rates.
//   */
//  public AngularVelocity3d getGyroAngularVelocity()
//  {
//    // Only required if you cant simulate the angular velocity of the gyro.
//    if (RobotBase.isSimulation())
//      return new AngularVelocity3d(RotationsPerSecond.zero(), RotationsPerSecond.zero(), RotationsPerSecond.zero());
//    return new AngularVelocity3d(gyro.getAngularVelocityXWorld().getValue(),
//                                 gyro.getAngularVelocityYWorld().getValue(),
//                                 gyro.getAngularVelocityZWorld().getValue());
//  }

  /**
   * Gets the measured pose (position and rotation) of the robot, as reported by odometry.
   *
   * @return The robot's pose.
   */
  public Pose2d getPose()
  {
    return drive.getPose();
  }

  /**
   * Reset the pose estimator (and, in simulation, the ground truth pose) to the given pose. PathPlanner uses this at the
   * start of an auto. It means "this is really where the robot is", so the alliance won't change the heading after it.
   *
   * @param pose Pose to reset to. Field relative, blue-origin.
   */
  public void resetOdometry(Pose2d pose)
  {
    forward.setFromField();
    drive.resetOdometry(pose);
  }

  /**
   * Get the {@link Field2d} used to display the robot's pose, so callers (e.g. vision subsystems) can publish
   * additional {@link org.wpilib.smartdashboard.FieldObject2d}s onto the same field widget instead of
   * creating their own. Nothing uses this right now.
   *
   * @return {@link Field2d} of the drive.
   */
  public Field2d getField2d()
  {
    return drive.getField2d();
  }

  /**
   * Fuse a vision-derived pose measurement, e.g. from a camera, into the drive's pose estimator. Nothing uses this right
   * now. Our cameras go through {@link #createVisionForwardingEstimator()} instead.
   *
   * @param visionPose        Vision-measured {@link Pose2d}, field relative, blue-origin.
   * @param timestampSeconds  Timestamp the measurement was taken at, matching {@link org.wpilib.system.Timer#getTimestamp()}.
   */
  public void addVisionMeasurement(Pose2d visionPose, double timestampSeconds)
  {
    drive.addVisionMeasurement(visionPose, timestampSeconds);
  }

  /**
   * Drive with a field relative {@link SwerveInputStream}. YAMS converts the field relative velocities with the same
   * heading its heading controller uses: the one from odometry, {@link #getHeading()}. The cameras correct that heading, so
   * a camera with the wrong position in the code can also make "forward" drift.
   *
   * <p>This is normal driving. Every 20 ms it asks the stream what the sticks want, and tells the wheels.
   *
   * @param stream Field relative {@link SwerveInputStream}.
   * @return {@link Command} that drives with the stream.
   */
  public Command driveFieldRelative(SwerveInputStream stream)
  {
    return run(() -> drive.setFieldRelativeChassisSpeeds(stream.get())).withName("Drive Field Relative");
  }

  /**
   * Create a {@link Command} that runs a full SysId characterization routine (quasistatic and dynamic, forward and
   * reverse) on a single swerve module's azimuth motor, the one that steers. It points the wheel straight ahead, then turns
  * it with more and more voltage to measure how the motor behaves. The drive motor isn't tested.
   *
   * <p>No button or opmode uses this right now. <b>It moves the wheels</b>, so if you add one, test it with the robot on
   * blocks and someone ready to disable it.
   *
   * @param moduleName Name of the module to test, e.g. "frontleft", "frontright", "backleft", or "backright".
   * @return {@link Command} that runs the full SysId routine on the given module.
   */
  public Command sysIdModule(String moduleName)
  {

    SwerveModule         module       = drive.getModule(moduleName).orElseThrow();
    SmartMotorController driveMotor   = module.getDriveMotorController();
    SmartMotorController azimuthMotor = module.getAzimuthMotorController();

    // Slow test: add 1 volt every second. Fast test: jump to 7 volts. Give up after 10 seconds.
    SysIdRoutine routine = new SysIdRoutine(
        new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(7), Seconds.of(10)),
        new SysIdRoutine.Mechanism(
            azimuthMotor::setVoltage,
            log -> log.motor(moduleName + "-azimuth")
                      .voltage(azimuthMotor.getVoltage())
                      .angularPosition(azimuthMotor.getMechanismPosition())
                      .angularVelocity(azimuthMotor.getMechanismVelocity()),
            this,
            moduleName + "-azimuth"
        )
    );

    // andThen() chains commands: each one starts when the one before it ends.
    return Commands.runOnce(() -> azimuthMotor.setPosition(Rotation2d.ZERO.getMeasure()))
                   .andThen(routine.quasistatic(SysIdRoutine.Direction.FORWARD))
                   .andThen(Commands.waitSeconds(1))
                   .andThen(routine.quasistatic(SysIdRoutine.Direction.REVERSE))
                   .andThen(Commands.waitSeconds(1))
                   .andThen(routine.dynamic(SysIdRoutine.Direction.FORWARD))
                   .andThen(Commands.waitSeconds(1))
                   .andThen(routine.dynamic(SysIdRoutine.Direction.REVERSE))
                   .withName("SysId " + moduleName + " Azimuth");
  }

  /**
   * The same as {@link #addVisionMeasurement(Pose2d, double)}, plus how much to trust it. Nothing uses this right now.
   *
   * @param pose             Where the camera thinks the robot is.
   * @param timestampSeconds When the picture was taken.
   * @param stdDevs          How unsure we are about x, y and the heading. Bigger numbers mean "trust it less".
   */
  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    drive.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  /**
   * The link between the cameras and the swerve. The camera library, YALL, only knows how to talk to a WPILib pose
   * estimator, but the swerve keeps its real one hidden inside {@code drive}. So this makes a stand-in: it looks like a pose
   * estimator, but anything the cameras tell it goes straight to the real one.
   *
   * <p>Only use it for passing camera measurements on. Its own position is never updated, so don't read a pose from it.
   *
   * @return The stand-in. RobotContainer hands it to PhotonVisionSubsystem.
   */
  public SwerveDrivePoseEstimator createVisionForwardingEstimator() {
  return new SwerveDrivePoseEstimator(
      drive.getKinematics(),
      gyro.getRotation2d(),
      drive.getModulePositions(),
      drive.getConfig().getInitialPose()) {
    @Override
    public void addVisionMeasurement(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs) {
      // The real pose estimator, the one the sticks and the autos use.
      drive.addVisionMeasurement(
          visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
      // Once a camera has settled which way we face, the alliance mustn't change it.
      forward.cameraMeasured(visionRobotPoseMeters.getRotation(), getHeading());
    }
  };
}


  /**
   * Simulation only: where the pretend robot really is. {@link #getPose()} is where the code <i>thinks</i> it is. The
   * pretend cameras need the real one.
   */
  public Pose2d getSimPose() {
    return drive.getSimPose();
  }


  /**
   * Runs every 20 ms, in every mode. The CommandScheduler calls it.
   *
   * <p><b>Don't remove updateTelemetry().</b> It sounds like it only sends numbers to the dashboard, but it's also what
   * updates the robot's position from the wheels and the gyro. Without it, the robot would lose track of where it is.
   *
   * <p>The second line fixes "forward" when the Driver Station says we're on the other alliance, unless an auto or a camera
   * already knows the real heading. The rules are in ForwardDirection.java.
   */
  @Override
  public void periodic()
  {
    drive.updateTelemetry();
    forward.checkAlliance(MatchState.getAlliance(), getHeading()).ifPresent(this::setHeading);
  }

  /** Simulation only: work out how far the pretend motors have moved the pretend robot. */
  @Override
  public void simulationPeriodic()
  {
    drive.simIterate();
  }

  /**
   * Make a second, separate position estimate. Nothing uses this or {@link #updatePoseEstimator} right now. Together they
   * would let us compare the cameras' answer with the wheels' answer.
   */
  public SwerveDrivePoseEstimator createPoseEstimator()
  {
    return new SwerveDrivePoseEstimator(drive.getKinematics(), gyro.getRotation2d(), drive.getModulePositions(), drive.getConfig().getInitialPose());
  }

  /** Update an estimate made by {@link #createPoseEstimator()}. It would have to be called every loop. */
  public void updatePoseEstimator(SwerveDrivePoseEstimator visionPoseEstimator)
  {
    visionPoseEstimator.update(gyro.getRotation2d(), drive.getModulePositions());
  }
}

