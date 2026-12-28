package first.robot.subsystems.swervedrive;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Makes sure "forward" on the sticks is away from the driver on both alliances.
 *
 * <p><b>The problem it solves:</b> the field's directions are the same for everyone. 0 degrees always faces the red wall. A
 * robot facing away from its driver is at 0 degrees on blue, but at 180 degrees on red. When the code starts it has to guess
 * which way the robot faces, and it doesn't know the alliance yet.
 *
 * <p><b>How it works:</b> it remembers where the heading came from.
 * <ul>
 *   <li><b>From the driver:</b> the guess at the start, or Menu + View. Both mean "facing away from the driver", so if the
 *   alliance turns out to be the other color, the heading has to turn around too.</li>
 *   <li><b>From the field:</b> an auto or a camera. That's the real heading, so the alliance never changes it.</li>
 * </ul>
 *
 * <p>This class only decides. {@link SwerveDriveSubsystem} is what changes the heading.
 */
class ForwardDirection
{

  /** True while the heading only means "away from the driver". */
  private boolean  fromDriver = true;
  /** The alliance the heading was set for. The code starts as if it's on blue. */
  private Alliance alliance   = Alliance.BLUE;

  /**
   * Call this every loop. The alliance can arrive late, or be changed in the Driver Station.
   *
   * @param newAlliance What the Driver Station says. Empty means it doesn't know yet.
   * @param heading     The robot's heading right now.
   * @return The heading to change to, or empty to leave it alone.
   */
  Optional<Rotation2d> checkAlliance(Optional<Alliance> newAlliance, Rotation2d heading)
  {
    if (newAlliance.isEmpty() || newAlliance.get() == alliance)
    {
      return Optional.empty();
    }
    alliance = newAlliance.get();
    // Turn the heading around instead of setting it to 180, so any turning since the code started still counts.
    return fromDriver ? Optional.of(heading.plus(Rotation2d.k180deg)) : Optional.empty();
  }

  /**
   * The driver says "the robot is facing away from me right now" (Menu + View).
   *
   * @param newAlliance What the Driver Station says. If it doesn't know, the last alliance it gave is used.
   * @return The heading to change to: 0 degrees on blue, 180 on red.
   */
  Rotation2d facingAwayFromDriver(Optional<Alliance> newAlliance)
  {
    alliance = newAlliance.orElse(alliance);
    fromDriver = true;
    return alliance == Alliance.RED ? Rotation2d.k180deg : Rotation2d.ZERO;
  }

  /** An auto has said exactly where the robot is on the field. */
  void setFromField()
  {
    fromDriver = false;
  }

  /**
   * A camera measured the heading. Each measurement only moves our heading a little, so one quick look at a tag doesn't
   * settle it. The camera has settled it once our heading is closer to the camera's than to the opposite direction.
   *
   * @param cameraHeading Which way the camera says the robot faces.
   * @param heading       The robot's heading, after that measurement was added.
   */
  void cameraMeasured(Rotation2d cameraHeading, Rotation2d heading)
  {
    if (Math.abs(cameraHeading.minus(heading).getDegrees()) < 90)
    {
      fromDriver = false;
    }
  }
}
