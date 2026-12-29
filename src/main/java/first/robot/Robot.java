// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.opmodes.PathPlannerAutoMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Timer;



/**
 * The VM is configured to automatically run this class, and to call the functions below, as described in the OpModeRobot
 * documentation. If you change the name of this class or the package after creating this project, you must also update
 * Main.java.
 *
 * <p><b>What changed from the TimedRobot version:</b> autonomousInit(), teleopInit() and utilityInit() are gone. Each of
 * those jobs is now its own class in the {@code opmodes} folder. OpModeRobot looks through this package when the code
 * starts and lists every class marked {@code @Autonomous}, {@code @Teleop} or {@code @Utility} in the Driver Station.
 * What is left here runs in every mode.
 *
 * <p><b>How it links up:</b> Main.java makes this. This makes {@link RobotContainer}, which makes the swerve, the cameras
 * and the controller. The opmodes get this Robot handed to them, and use {@link #getContainer()} to reach all of that.
 */
public class Robot extends OpModeRobot
{

  // The one Robot there is, for getInstance() below. Nothing uses getInstance() yet.
  private static Robot instance;

  // Owns every part of the robot. The "m_" just means "a variable that belongs to this class".
  private final RobotContainer m_robotContainer;

  // Counts the time since the robot was disabled. See disabledPeriodic().
  private final Timer disabledTimer;

  private final DoublePublisher matchTimePub = NetworkTableInstance.getDefault()
    .getDoubleTopic("/Dashboard/MatchTime")
    .publish();

  /**
   * This function is run when the robot is first started up and should be used for any initialization code.
   */
  public Robot()
  {
    instance = this;
    // Instantiate our RobotContainer.  This creates the swerve, the camera and the controller.
    m_robotContainer = new RobotContainer();

    // Add one autonomous opmode for each auto made in PathPlanner. These have no class of their own to mark with
    // @Autonomous, so they are added by name. A new auto shows up here by itself after the next deploy.
    for (String autoName : m_robotContainer.getAutoNames())
    {
      addOpMode(RobotMode.AUTONOMOUS, autoName, "PathPlanner", () -> new PathPlannerAutoMode(this, autoName));
    }
    // Send the finished list to the Driver Station.
    publishOpModes();

    // This timer is from the example project. The idea was to brake when the robot is disabled so it stops quickly, then
    // let go a few seconds later so people can push it. The "let go" part was never written, so for now it only counts.
    disabledTimer = new Timer();

    // In simulation there's often no controller plugged in, so don't fill the screen with warnings about it.
    if (isSimulation())
    {
      DriverStationBackend.silenceJoystickConnectionAlert(true);
    }
  }

  public static Robot getInstance()
  {
    return instance;
  }

  /**
   * @return The {@link RobotContainer}, so the opmodes can use the robot's subsystems and commands.
   */
  public RobotContainer getContainer()
  {
    return m_robotContainer;
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics that you want ran
   * during disabled, autonomous, teleoperated and utility. It also runs when no opmode is selected.
   */
  @Override
  public void robotPeriodic()
  {
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    //
    // In plain words: this one line is the heartbeat of the robot. 50 times a second it updates the swerve and the cameras
    // (their periodic() methods), then runs whichever command has the drive. If it's removed, nothing moves.
    CommandScheduler.getInstance().run();

    matchTimePub.set(DriverStationBackend.getMatchTime());
  }

  /**
   * This function is called once each time the robot enters Disabled mode.
   */
  @Override
  public void disabledInit()
  {
    disabledTimer.reset();
    disabledTimer.start();
  }
  
  /**
   * This function is called every 20 ms while the robot is disabled. It only stops the timer once WHEEL_LOCK_TIME is up.
   * It doesn't tell the motors anything, so whether the wheels brake or roll freely is up to the motor settings YAGSL
   * picks: the driving motors roll freely and the steering motors brake.
   */
  @Override
  public void disabledPeriodic()
  {
    if (disabledTimer.hasElapsed(Constants.DrivebaseConstants.WHEEL_LOCK_TIME))
    {
      disabledTimer.stop();
      disabledTimer.reset();
    }
  }

  /**
   * This function is called once when a simulation starts. It's empty because the parts simulate themselves.
   */
  @Override
  public void simulationInit()
  {
  }

  /**
   * This function is called periodically whilst in simulation. It's empty because each subsystem has its own
   * simulationPeriodic(), which the CommandScheduler calls.
   */
  @Override
  public void simulationPeriodic()
  {
  }
}
