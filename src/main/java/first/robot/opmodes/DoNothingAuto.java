package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.Autonomous;

/** Stand still for the whole of autonomous. This is what "None" was in the old dashboard chooser. */
@Autonomous(name = "Do Nothing", description = "Stand still")
public class DoNothingAuto extends CommandOpMode
{

  public DoNothingAuto(Robot robot)
  {
    super(robot);
  }
}
