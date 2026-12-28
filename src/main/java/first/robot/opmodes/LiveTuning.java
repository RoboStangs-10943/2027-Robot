package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Utility;

/**
 * For YAMS' live tuning. It holds the drive with a command that does nothing, so no driving command can fight the tuning
 * command that you start from the dashboard. See the "Live tuning" section of the README.
 *
 * <p>Tuning moves the robot. Do it in simulation or with the wheels off the ground.
 */
@Utility(name = "Live Tuning", description = "Tune the swerve from the dashboard. The robot can move!")
public class LiveTuning extends CommandOpMode
{

  public LiveTuning(Robot robot)
  {
    super(robot);
  }

  @Override
  public void start()
  {
    super.start();
    // Take the swerve and hold it, so nothing else drives. The tuning command from the dashboard then takes over from this.
    CommandScheduler.getInstance().schedule(container.liveTuningCommand());
  }
}
