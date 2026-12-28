// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MilliOhms;
import static org.wpilib.units.Units.Volts;

import com.pathplanner.lib.auto.AutoBuilder;
import first.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import first.robot.subsystems.vision.PhotonVisionSubsystem;
import java.util.List;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.event.EventLoop;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import yams.commands2.swerve.SwerveInputStream;
import yams.core.motorcontrollers.simulation.BatterySim;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and trigger mappings) should be declared here.
 *
 * <p><b>Opmode version:</b> this class still owns the subsystems, the controller and the commands. What changed is
 * <i>when</i> they are used: the classes in the {@code opmodes} folder call the methods below when the drive team picks
 * an opmode in the Driver Station.
 *
 * <p><b>Words you need for this file:</b>
 * <ul>
 *   <li><b>Subsystem:</b> one part of the robot, like the swerve. Only one command can use it at a time.</li>
 *   <li><b>Command:</b> something the robot does, like "drive with the sticks" or "stand still".</li>
 *   <li><b>Default command:</b> what a subsystem does when no other command is using it.</li>
 *   <li><b>{@code () ->}</b> means "work this out later, every time you need it". {@code driverXbox.getLeftY()} is where
 *   the stick is right now. {@code () -> driverXbox.getLeftY()} is a way to keep asking.</li>
 *   <li><b>Pose:</b> where the robot is on the field (x and y in meters) and which way it faces.</li>
 * </ul>
 */
public class RobotContainer
{

  // The four wheels. Making this reads the settings in deploy/swerve and sets up all 8 motors.
  private final SwerveDriveSubsystem     swerve          = new SwerveDriveSubsystem();

  // The driver's Xbox controller. The 0 is its slot in the Driver Station. If the sticks do nothing, check that slot first.
  // Replace with CommandPS4Controller or CommandJoystick if needed
  final         CommandXboxController driverXbox = new CommandXboxController(0);
  // The robot's subsystems and commands are defined here...
  // The dashboard auto chooser is gone: autos are now picked in the Driver Station. See Robot.java, which adds one
  // autonomous opmode for each file in deploy/pathplanner/autos (e.g. "New Auto"), so new autos still show up by
  // themselves.

  // The four cameras are switched on here. Creating this is all it needs: the CommandScheduler then calls its periodic()
  // every loop, in every opmode, which passes what the cameras see to the swerve's position estimate. To run without
  // cameras, comment this line out. The camera names and positions are at the top of PhotonVisionSubsystem.java.
  // Nothing else mentions "vision", so VS Code may call it unused. Keep it, or the cameras never start. The next line
  // stops a clean-up from removing it.
  // The three things handed over are links to the swerve: which way the robot faces, where to send what the cameras see,
  // and (in simulation only) where the pretend robot really is, so the pretend cameras know what they can see.
  @SuppressWarnings("unused")
  private final PhotonVisionSubsystem vision = new PhotonVisionSubsystem(swerve::getHeading, swerve.createVisionForwardingEstimator(), swerve::getSimPose);

  // Toggled with the A button to switch the drive stream between angular velocity control (right stick X spins the
  // robot) and heading control (the right stick points the way the robot should face).
  private       boolean headingControlEnabled = false;

  // Field relative drive stream. Xbox sticks read negative when pushed forward/left, so every axis is negated:
  //  - translation: left stick forward drives away from the driver station, left drives left.
  //  - angular velocity: right stick right spins clockwise (YAMS' positive rotation is counter-clockwise).
  //  - heading: the right stick points the direction to face, so up faces away from the driver station on blue.
  // The left stick is alliance relative: YAMS flips it on red, so forward is still away from the driver.
  //
  // KNOWN PROBLEM ON RED: YAMS 2026.12.03, the version we use, doesn't flip the heading stick. After pressing A on the red
  // alliance, the right stick points the robot the opposite way. YAMS 2026.12.18 flips it. (From reading YAMS' code, not
  // tried on a robot. See "Known problems" in CODE GUIDE.md.)
  //
  // TOP SPEED: nothing here sets one, so YAMS uses its own, 4 meters per second and 1 full turn per second at full stick.
  // To change it, add .withMaximumLinearVelocity(...) or .withMaximumAngularVelocity(...) to this list. MAX_SPEED in
  // Constants.java isn't used.
  //
  // withDeadband(0.05) ignores the first 5% of each stick, so a stick that isn't perfectly centered can't move the robot.
  private final SwerveInputStream driveStream = swerve.getAngularVelocityStream(() -> -driverXbox.getLeftY(),
                                                                                 () -> -driverXbox.getLeftX(),
                                                                                 () -> -driverXbox.getRightX())
                                                       .withControllerHeadingAxis(
                                                           () -> -driverXbox.getRightX(),
                                                           () -> -driverXbox.getRightY())
                                                       .withHeadingControl(() -> headingControlEnabled)
                                                       .withDeadband(0.05)
                                                       .withAllianceRelativeControl();

  // Drives with the sticks. Made once here and switched on by startDriving().
  private final Command driveWithSticks = swerve.driveFieldRelative(driveStream);
  // Does nothing but stand still. This is what runs whenever no opmode is asking for anything else.
  // Both of these are only made here. A command does nothing until it's scheduled or set as the default command.
  private final Command holdStill       = swerve.holdStill();

  public RobotContainer()
  {
    configureBatterySim();

    // Standing still is the starting point. Only the "Normal Driving" opmode turns the sticks on.
    swerve.setDefaultCommand(holdStill);
  }

  /**
   * Configure the simulated battery's state-of-charge curve and discharge behavior.
   *
   * <p>Simulation only. It doesn't touch the real battery. Each {@code put()} says "when the battery is this full (1.00 is
   * full), it gives this many volts", and these are the numbers for a worn battery, so the simulation isn't too kind.
   */
  private void configureBatterySim()
  {
    InterpolatingDoubleTreeMap wornBatteryCurve = new InterpolatingDoubleTreeMap();
    wornBatteryCurve.put(0.00, 6.0);
    wornBatteryCurve.put(0.05, 6.5);
    wornBatteryCurve.put(0.10, 9.5);
    wornBatteryCurve.put(0.20, 10.2);
    wornBatteryCurve.put(0.40, 10.6);
    wornBatteryCurve.put(0.60, 10.9);
    wornBatteryCurve.put(0.80, 11.2);
    wornBatteryCurve.put(0.90, 11.4);
    wornBatteryCurve.put(1.00, 11.6);
    BatterySim.replaceSOCInterpolation(wornBatteryCurve);
    BatterySim.enableDischarge(18, Volts.of(11), MilliOhms.of(20));
  }

  /**
   * Use this method to define your trigger->command mappings. These are the driver's buttons, the same as before.
   *
   * <p>In Commands v2 a button normally works in every mode, for as long as the code runs. To make these work only while
   * one opmode is selected, they are attached to that opmode's own {@link EventLoop} (a list of buttons to check).
   * When the opmode goes away, nobody checks its list any more, so its buttons stop working.
   *
   * @param buttons The opmode's list of buttons. Pass it to every button you add here, like {@code b(buttons)}.
   */
  public void configureDriverBindings(EventLoop buttons)
  {
    // onTrue = once, when the button is pressed. whileTrue = for as long as it's held, then stop.

    // A: switch how the right stick turns the robot. The "!" means "the opposite of", so each press swaps it. It stays
    // switched when the opmode ends, until A is pressed again or the code restarts.
    driverXbox.a(buttons).onTrue(Commands.runOnce(() -> headingControlEnabled = !headingControlEnabled));

    // X and Y MOVE THE ROBOT BY THEMSELVES, so keep everyone clear. Both go to the same example spot: 3 meters along the
    // field, 3 meters across, turned to 180 degrees. X uses PathPlanner and plans a way around the field's obstacles, but
    // its map (navgrid.json) is still the 2025 field. Y uses YAMS and goes straight there, steering around nothing.
    // The spot is always measured from the blue corner of the field. It isn't flipped on red, so on the red alliance the
    // robot would set off for the blue end.
    driverXbox.x(buttons).whileTrue(swerve.driveToPose(new Pose2d(Meters.of(3), Meters.of(3), Rotation2d.fromDegrees(180))));
    driverXbox.y(buttons).whileTrue(swerve.driveToPoseYAMS(new Pose2d(Meters.of(3), Meters.of(3), Rotation2d.fromDegrees(180))));

    // Menu + View together: set the heading back to 0 degrees, which means "facing the red alliance wall". On blue, do it
    // with the robot facing away from the driver. On red, do it with the robot facing TOWARD the driver, or the left stick
    // will drive backward.
    driverXbox.menu(buttons).and(driverXbox.view(buttons)).onTrue(swerve.zeroOdometryHeading());
  }

  /**
   * Turn the sticks on. Driving becomes the default command, so it starts by itself and comes back after a button like X
   * or Y is let go. Undone by {@link #stopRobot()}.
   */
  public void startDriving()
  {
    swerve.setDefaultCommand(driveWithSticks);
  }

  /**
   * Stop everything: turn the sticks off, cancel every running command and tell the wheels to stop. Every opmode calls
   * this when it starts and when it ends, so nothing is left over from one opmode to the next.
   */
  public void stopRobot()
  {
    swerve.setDefaultCommand(holdStill);
    CommandScheduler.getInstance().cancelAll();
    // Cancelling a PathPlanner path does not stop the wheels by itself, so do it here.
    swerve.stop();
  }

  /**
   * Used by the Live Tuning opmode. "Idle" holds the swerve without telling it anything, so the default command can't run
   * and undo what the tuning is doing.
   *
   * @return A command that keeps the drive free for YAMS' live tuning. See the "Live tuning" section of the README.
   */
  public Command liveTuningCommand()
  {
    return Commands.idle(swerve).withName("Live Tuning");
  }

  /**
   * @return The swerve drive, for the tests in src/test to check who is driving.
   */
  SwerveDriveSubsystem getSwerve()
  {
    return swerve;
  }

  /**
   * Robot.java uses this to add one autonomous opmode for each auto.
   *
   * @return The names of the autos made in PathPlanner, read from deploy/pathplanner/autos.
   */
  public List<String> getAutoNames()
  {
    return AutoBuilder.getAllAutoNames();
  }

  /**
   * Load an auto that was made in PathPlanner. PathPlannerAutoMode.java uses this when the auto is picked. It only works
   * because SwerveDriveSubsystem told PathPlanner how to drive this robot, in configurePathPlanner().
   *
   * @param name The auto's name in PathPlanner.
   * @return the command to run in autonomous
   */
  public Command buildAuto(String name)
  {
    return AutoBuilder.buildAuto(name);
  }

}
