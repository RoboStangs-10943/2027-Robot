package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.Autonomous;

/**
 * Stand still for the whole of autonomous. This is what "None" was in the old dashboard chooser.
 *
 * <p>It looks empty because it doesn't need anything. CommandOpMode already stops the robot at the start and the end, and
 * the swerve's default command is to stand still. The {@code @Autonomous} line is what puts it in the Driver Station.
 */
@Autonomous(name = "Do Nothing", description = "Stand still")
public class DoNothingAuto extends CommandOpMode
{

  public DoNothingAuto(Robot robot)
  {
    super(robot);
  }
}
