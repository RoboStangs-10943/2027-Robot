package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.Teleop;

/**
 * Normal driving with the Xbox controller. The controls are in RobotContainer: the sticks in {@code driveStream} and the
 * buttons in {@code configureDriverBindings()}.
 *
 * <p>This is the file to copy when we want another teleop mode.
 */
@Teleop(name = "Normal Driving", description = "Drive with the Xbox controller")
public class NormalDriving extends CommandOpMode
{

  public NormalDriving(Robot robot)
  {
    super(robot);
    // Hand our button list to RobotContainer, which fills it with A, X, Y and Menu + View.
    container.configureDriverBindings(buttons);
  }

  @Override
  public void start()
  {
    // First stop anything left over from the last mode, then turn the sticks on. The order matters: stopRobot(), inside
    // super.start(), turns the sticks off.
    super.start();
    container.startDriving();
  }
}
