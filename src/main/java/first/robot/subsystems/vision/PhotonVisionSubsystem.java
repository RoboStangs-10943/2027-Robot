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

public class PhotonVisionSubsystem extends SubsystemBase {

    @FunctionalInterface
    public interface VisionMeasurementConsumer {
        void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
    }

    private final Supplier<Rotation2d> headingSupplier;
    private final SwerveDrivePoseEstimator poseEstimator;
    private final Supplier<Pose2d> simPoseSupplier;

    private final VisionCamera frontRight =
    new PhotonVisionWrapper(
        new PhotonCamera("frontRight"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.ARDUCAM_OV9281)
            .withRobotToCamera(
                Inches.of(10), Inches.of(-10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.zero()));

private final VisionCamera frontLeft =
    new PhotonVisionWrapper(
        new PhotonCamera("frontLeft"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.ARDUCAM_OV9281)
            .withRobotToCamera(
                Inches.of(10), Inches.of(10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.zero()));

private final VisionCamera backRight =
    new PhotonVisionWrapper(
        new PhotonCamera("backRight"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.ARDUCAM_OV9281)
            .withRobotToCamera(
                Inches.of(-10), Inches.of(-10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.of(180)));

private final VisionCamera backLeft =
    new PhotonVisionWrapper(
        new PhotonCamera("backLeft"),
        new VisionCameraConfig()
            .withCameraModel(CameraModel.ARDUCAM_OV9281)
            .withRobotToCamera(
                Inches.of(-10), Inches.of(10), Inches.of(8),
                Degrees.zero(), Degrees.of(-15), Degrees.of(180)));

    private final VisionSystem vision;

    public PhotonVisionSubsystem(Supplier<Rotation2d> headingSupplier, SwerveDrivePoseEstimator poseEstimator, Supplier<Pose2d> simPoseSupplier) {
        this.headingSupplier = headingSupplier;
        this.poseEstimator = poseEstimator;
        this.simPoseSupplier = simPoseSupplier;

        vision = new VisionSystem(frontRight, frontLeft, backRight, backLeft);
    }

    @Override
  public void periodic() {
    vision.setRobotOrientation(headingSupplier.get());
    vision.update();
    vision.addVisionMeasurements(poseEstimator);
  }

  @Override
  public void simulationPeriodic() {
    VisionSim.getDefault().update(simPoseSupplier.get());
  }

}