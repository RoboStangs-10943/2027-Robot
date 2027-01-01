package first.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.SimHooks;
import yall.sim.VisionSim;

/**
 * Smoke test: builds the whole robot (YAGSL JSON parsing, the YAMS swerve drive, and PathPlanner) in simulation and
 * runs the scheduler for a second, so a broken JSON config, vendordep, or API change fails the build instead of the
 * robot.
 */
class RobotContainerTest
{

  @BeforeAll
  static void initializeHal()
  {
    HAL.initialize();
  }

  @Test
  void robotContainerBuildsAndRuns()
  {
    RobotContainer container = new RobotContainer();
    // Autos are now picked in the Driver Station, so load every one of them here instead of asking a chooser.
    for (String autoName : container.getAutoNames())
    {
      assertNotNull(container.buildAuto(autoName));
    }
    assertDoesNotThrow(() -> {
      for (int i = 0; i < 50; i++)
      {
        CommandScheduler.getInstance().run();
        SimHooks.stepTiming(0.02);
      }
    });
    assertPretendCamerasAreThriftiestCams();
  }

  /**
   * The pretend cameras see what the real ones would. The numbers are from The Thrifty Bot's page about the Thriftiest Cam's
   * lens: 82 degrees across, and 56 up and down. If we change cameras or lenses, change them here too.
   */
  private static void assertPretendCamerasAreThriftiestCams()
  {
    for (String name : List.of("frontRight", "frontLeft", "backRight", "backLeft"))
    {
      SimCameraProperties camera = VisionSim.getDefault().getCameraSim(name).orElseThrow().prop;
      assertEquals(1280, camera.getResWidth(), name);
      assertEquals(800, camera.getResHeight(), name);
      assertEquals(82, camera.getHorizFOV().getDegrees(), 0.5, name + " sees this far across");
      assertEquals(56, camera.getVertFOV().getDegrees(), 0.5, name + " sees this far up and down");
    }
  }
}
