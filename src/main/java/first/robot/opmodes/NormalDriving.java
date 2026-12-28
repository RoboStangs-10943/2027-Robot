package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.Teleop;

/**
 * Normal driving with the Xbox controller. The controls are in RobotContainer: the sticks in {@code driveStream} and the
 * buttons in {@code configureDriverBindings()}.
 */
@Teleop(name = "Normal Driving", description = "Drive with the Xbox controller")
public class NormalDriving extends CommandOpMode
{

  public NormalDriving(Robot robot)
  {
    super(robot);
    container.configureDriverBindings(buttons);
  }

  @Override
  public void start()
  {
    super.start();
    container.startDriving();
  }
}
