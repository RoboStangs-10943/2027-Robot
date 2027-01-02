package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Inches;

import java.util.function.Supplier;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.linalg.Matrix;

import yall.VisionSystem;
import yall.VisionCamera;
import yall.VisionCameraConfig;
import yall.cameras.PhotonVisionWrapper;
import yall.sim.CameraModel;
import yall.sim.VisionSim;

import org.photonvision.PhotonCamera;

/**
 * The four cameras. They look for AprilTags, the square markers on the field. Every tag's place on the field is known, so
 * seeing one tells us where the robot is.
 *
 * <p><b>Who does what:</b> the pictures are handled by PhotonVision, on its own small computer. This code only gets the
 * answers. A library called YALL throws out answers that can't be right (off the field, too far away, too old), decides how
 * much to trust the rest, and passes them to the swerve's position estimate.
 *
 * <p><b>How it links up:</b> RobotContainer makes this and hands it three links to SwerveDriveSubsystem. Nothing has to
 * start it after that, because the CommandScheduler calls periodic() by itself.
 *
 * <p><b>The camera positions below are placeholders.</b> Measure them on the real robot, or the robot will think it's
 * somewhere it isn't.
 */
public class PhotonVisionSubsystem extends SubsystemBase {

    /** Not used right now. */
    @FunctionalInterface
    public interface VisionMeasurementConsumer {
        void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
    }

    // Which way the robot faces. Comes from the swerve.
    private final Supplier<Rotation2d> headingSupplier;
    // Where to send what the cameras see. This is a stand-in that passes it on to the swerve's real position estimate. See
    // createVisionForwardingEstimator() in SwerveDriveSubsystem.java.
    private final SwerveDrivePoseEstimator poseEstimator;
    // Simulation only: where the pretend robot really is.
    private final Supplier<Pose2d> simPoseSupplier;

    // ---- The four cameras ----
    // To fix a camera, change it here:
    //  - The name in quotes has to match the camera's name in PhotonVision exactly, capital letters too.
    //  - The three Inches are forward, left and up, from the middle of the robot at floor level. Minus means behind or right.
    //  - The three Degrees are roll, pitch and yaw. Pitch -15 is tilted UP 15 degrees. Yaw 180 faces backward.
    //  - THRIFTIEST_CAM is the kind of camera: The Thrifty Bot's Thriftiest Cam (TTB-0370), with the lens it comes with. It's
    //    only used for the pretend cameras in simulation, so they see as much as the real ones: 82 degrees across and 56 up
    //    and down. It changes nothing on the real robot. Another lens would need other numbers.
    //  - The positions are still placeholders. Our design for the camera mounts points each camera out of its own corner, but
    //    it hasn't been printed yet. Once the mounts are on the robot, measure them and change the numbers below.

    private final VisionCamera frontRight =
    new PhotonVisionWrapper(
        new PhotonCamera("frontRight"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.THRIFTIEST_CAM)
            .withRobotToCamera(
                Inches.of(10), Inches.of(-10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.of(-45)));

private final VisionCamera frontLeft =
    new PhotonVisionWrapper(
        new PhotonCamera("frontLeft"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.THRIFTIEST_CAM)
            .withRobotToCamera(
                Inches.of(10), Inches.of(10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.of(-315)));

private final VisionCamera backRight =
    new PhotonVisionWrapper(
        new PhotonCamera("backRight"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.THRIFTIEST_CAM)
            .withRobotToCamera(
                Inches.of(-10), Inches.of(-10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.of(-135)));

private final VisionCamera backLeft =
    new PhotonVisionWrapper(
        new PhotonCamera("backLeft"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.THRIFTIEST_CAM)
            .withRobotToCamera(
                Inches.of(-10), Inches.of(10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.of(-225)));

    private final VisionSystem vision;

    public PhotonVisionSubsystem(Supplier<Rotation2d> headingSupplier, SwerveDrivePoseEstimator poseEstimator, Supplier<Pose2d> simPoseSupplier) {
        this.headingSupplier = headingSupplier;
        this.poseEstimator = poseEstimator;
        this.simPoseSupplier = simPoseSupplier;

        // Put all four together, so one call updates every camera.
        vision = new VisionSystem(frontRight, frontLeft, backRight, backLeft);
    }

    /** Runs every 20 ms, even while disabled, so the robot can work out where it is before the match starts. */
    @Override
  public void periodic() {
    // 1. Tell the cameras which way we face. YALL only needs this in its "heading assisted" mode, which isn't switched on.
    vision.setRobotOrientation(headingSupplier.get());
    // 2. Get the newest answers from all four cameras.
    vision.update();
    // 3. Send the good ones to the swerve.
    vision.addVisionMeasurements(poseEstimator);
  }

  /** Simulation only: move the pretend cameras to where the pretend robot is, so they see the right tags. */
  @Override
  public void simulationPeriodic() {
    VisionSim.getDefault().update(simPoseSupplier.get());
  }

}
