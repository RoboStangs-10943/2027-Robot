package first.robot.opmodes;

import first.robot.Robot;
import first.robot.RobotContainer;
import org.wpilib.event.EventLoop;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * The parts that every one of our opmodes shares. It isn't an opmode itself (it has no {@code @Teleop} or similar mark),
 * so it never shows up in the Driver Station.
 *
 * <p>The life of an opmode, in order:
 * <ol>
 *   <li><b>Constructor:</b> it was picked in the Driver Station. The robot is normally still disabled.</li>
 *   <li><b>disabledPeriodic():</b> over and over while it waits.</li>
 *   <li><b>start():</b> once, when the robot is enabled.</li>
 *   <li><b>periodic():</b> every 20 ms while the robot is enabled.</li>
 *   <li><b>end():</b> once, when the robot is disabled or another opmode takes over.</li>
 * </ol>
 * After that it is thrown away, and a new one is made for the next run.
 *
 * <p>Commands don't run from here. Robot.robotPeriodic() runs the CommandScheduler in every mode, as it always has.
 *
 * <p>"abstract" means nobody can use this class by itself. The other files in this folder say "extends CommandOpMode",
 * which gives them everything here for free, and they only add what's different about them.
 */
public abstract class CommandOpMode extends PeriodicOpMode
{

  /** The way from an opmode to the rest of the robot: the swerve, the sticks and the buttons. */
  protected final RobotContainer container;

  /**
   * The buttons that belong to this opmode. They are checked by this opmode and nobody else, so they stop working when
   * it ends.
   */
  protected final EventLoop buttons = new EventLoop();

  protected CommandOpMode(Robot robot)
  {
    container = robot.getContainer();
  }

  /**
   * Check the buttons while disabled too. Menu + View works while disabled, so forward can be set before a match. The other
   * commands can't start while disabled, and a button that was already held when the robot gets enabled doesn't count as a
   * new press.
   */
  @Override
  public void disabledPeriodic()
  {
    buttons.poll();
  }

  /** Start from a clean robot. If you override this, call super.start() first. */
  @Override
  public void start()
  {
    container.stopRobot();
  }

  /** Check the buttons, every 20 ms while enabled. "Poll" means look at each button once and see if it changed. */
  @Override
  public void periodic()
  {
    buttons.poll();
  }

  /** Leave a stopped robot behind. If you override this, call super.end() too. */
  @Override
  public void end()
  {
    container.stopRobot();
  }
}
