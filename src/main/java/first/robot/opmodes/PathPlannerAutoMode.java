package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.DriverStationErrors;

/**
 * Runs one auto made in PathPlanner. Robot.java adds this to the Driver Station once for each auto, so it has no
 * {@code @Autonomous} mark here.
 *
 * <p>When the auto finishes, the robot stands still. The sticks stay off until a teleop opmode starts.
 */
public class PathPlannerAutoMode extends CommandOpMode
{

  /** The whole auto, ready to go: every path in it, one after another. */
  private final Command autoCommand;

  public PathPlannerAutoMode(Robot robot, String autoName)
  {
    super(robot);
    autoCommand = load(autoName);
  }

  /** Load the auto now, while the robot is disabled, so there is no delay when it is enabled. */
  private Command load(String autoName)
  {
    try
    {
      return container.buildAuto(autoName);
    } catch (RuntimeException e)
    {
      // A broken auto should cost us that auto, not crash the whole robot program.
      DriverStationErrors.reportError("Could not load auto \"" + autoName + "\": " + e.getMessage(), e.getStackTrace());
      // Commands.none() is a command that does nothing, so the robot just stands still.
      return Commands.none();
    }
  }

  @Override
  public void start()
  {
    super.start();
    //Print the selected autonomous command upon autonomous init
    System.out.println("Auto selected: " + autoCommand.getName());
    // Start it. From here the CommandScheduler runs it every 20 ms until it finishes or the robot is disabled.
    CommandScheduler.getInstance().schedule(autoCommand);
  }
}
