package first.robot.subsystems.swervedrive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Rotation2d;

/** Checks the rules in ForwardDirection by themselves, with no robot. {@link RedAllianceTest} checks them on the whole drive. */
class ForwardDirectionTest
{

  private static final Optional<Alliance> UNKNOWN = Optional.empty();
  private static final Optional<Alliance> BLUE    = Optional.of(Alliance.BLUE);
  private static final Optional<Alliance> RED     = Optional.of(Alliance.RED);

  private final ForwardDirection forward = new ForwardDirection();
  /** What the robot thinks its heading is. */
  private       Rotation2d       heading = Rotation2d.ZERO;

  private void alliance(Optional<Alliance> alliance)
  {
    heading = forward.checkAlliance(alliance, heading).orElse(heading);
  }

  private void assertHeading(double degrees, String why)
  {
    assertEquals(0, heading.minus(Rotation2d.fromDegrees(degrees)).getDegrees(), 1e-6, why);
  }

  @Test
  void startsFacingAwayFromTheDriverOnBothAlliances()
  {
    alliance(BLUE);
    assertHeading(0, "blue");
    alliance(RED);
    assertHeading(180, "red");
    alliance(RED);
    assertHeading(180, "it only turns around once");
    alliance(BLUE);
    assertHeading(0, "changed back in the Driver Station");
  }

  @Test
  void allianceCanArriveLate()
  {
    alliance(UNKNOWN);
    assertHeading(0, "no alliance yet");
    heading = Rotation2d.fromDegrees(30);
    alliance(RED);
    assertHeading(210, "turning before the alliance arrived still counts");
    alliance(UNKNOWN);
    assertHeading(210, "losing the Driver Station changes nothing");
    alliance(RED);
    assertHeading(210, "and neither does getting it back");
  }

  @Test
  void allianceNeverChangesAFieldHeading()
  {
    forward.setFromField();
    heading = Rotation2d.fromDegrees(45);
    alliance(RED);
    assertHeading(45, "an auto set this one");
  }

  @Test
  void menuAndViewMeansAwayFromTheDriver()
  {
    forward.setFromField();
    assertEquals(0, forward.facingAwayFromDriver(BLUE).getDegrees(), 1e-6);
    assertEquals(180, Math.abs(forward.facingAwayFromDriver(RED).getDegrees()), 1e-6);
    assertEquals(180, Math.abs(forward.facingAwayFromDriver(UNKNOWN).getDegrees()), 1e-6, "uses the last alliance it knew");
  }

  @Test
  void menuAndViewStillWorksIfTheAllianceArrivesAfterIt()
  {
    heading = forward.facingAwayFromDriver(UNKNOWN);
    alliance(RED);
    assertHeading(180, "red");
  }

  @Test
  void aCameraHasToSettleTheHeadingFirst()
  {
    // One quick look at a tag has only moved us 2 degrees toward 180, so the guess is still wrong and has to turn around.
    heading = Rotation2d.fromDegrees(2);
    forward.cameraMeasured(Rotation2d.k180deg, heading);
    alliance(RED);
    assertHeading(182, "not settled yet");

    // Now the two agree, so the camera is trusted from here on.
    forward.cameraMeasured(Rotation2d.k180deg, heading);
    assertTrue(forward.checkAlliance(BLUE, heading).isEmpty(), "settled by the camera");
  }
}
