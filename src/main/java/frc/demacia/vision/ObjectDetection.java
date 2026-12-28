package frc.demacia.vision;

import static frc.demacia.vision.ObjectDetectionConstants.*;

import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.demacia.RobotPose.RobotPose;
import frc.demacia.RobotPose.Vision.LimelightHelpers;

public class ObjectDetection extends SubsystemBase {

    private final DoubleArraySubscriber frames = NetworkTableInstance.getDefault()
        .getTable(CAMERA_NAME)
        .getDoubleArrayTopic("llpython")
        .subscribe(new double[0], PubSubOption.keepDuplicates(true));

    private final Field2d field = new Field2d();

    private Optional<Translation2d> cameraTarget = Optional.empty();
    private Optional<Translation2d> robotTarget = Optional.empty();
    private Optional<Translation2d> fieldTarget = Optional.empty();

    public ObjectDetection() {
        SmartDashboard.putString("ObjectDetection/GamePiece", GAME_PIECE_NAME);
        SmartDashboard.putData("ObjectDetection/Field", field);
    }

    public Pose2d getRobotPose() {
        return RobotPose.getInstance().getEstimatedPose();
    }

    public boolean hasTarget() {
        return fieldTarget.isPresent();
    }

    public Optional<Translation2d> getTargetRelativeToCamera() {
        return cameraTarget;
    }

    public Optional<Translation2d> getTargetRelativeToRobot() {
        return robotTarget;
    }

    public Optional<Translation2d> getTargetFieldPosition() {
        return fieldTarget;
    }

    static Optional<Translation2d> decode(double[] data) {
        // llpython sends detection, horizontal distance in cm, cx, cy, width, height, area, spare.
        if (data.length < 4
                || data[0] != 1
                || !Double.isFinite(data[1])
                || data[1] <= 0
                || !(data[2] >= 0 && data[2] < IMAGE_WIDTH && data[3] >= 0 && data[3] < IMAGE_HEIGHT)) {
            return Optional.empty();
        }

        double left = (CENTER_X - data[2]) / FX;
        double down = (data[3] - CENTER_Y) / FY;
        double forward = Math.cos(PITCH) - down * Math.sin(PITCH);

        return Optional.of(new Translation2d(
            data[1] / 100.0,
            new Rotation2d(forward, left)
        ));
    }

    static Translation2d toRobot(Translation2d target) {
        return CAMERA_OFFSET.plus(target.rotateBy(CAMERA_YAW));
    }

    static Translation2d toField(Translation2d target, Pose2d pose) {
        return pose.getTranslation().plus(target.rotateBy(pose.getRotation()));
    }

    @Override
    public void periodic() {
        var frame = frames.getAtomic();

        double latencyMs = LimelightHelpers.getLatency_Capture(CAMERA_NAME)
            + LimelightHelpers.getLatency_Pipeline(CAMERA_NAME);
        double captureTime = frame.timestamp * 1e-6 - latencyMs * 1e-3;
        double age = Timer.getFPGATimestamp() - captureTime;

        cameraTarget = frame.timestamp > 0 && age >= 0 && age <= MAX_AGE_SECONDS
            ? decode(frame.value)
            : Optional.empty();

        robotTarget = cameraTarget.map(ObjectDetection::toRobot);
        fieldTarget = robotTarget.map(target -> toField(
            target,
            RobotPose.getInstance().getEstimatedPoseAt(captureTime)
        ));

        field.setRobotPose(getRobotPose());
        var marker = field.getObject(GAME_PIECE_NAME);

        if (fieldTarget.isPresent()) {
            marker.setPose(new Pose2d(fieldTarget.get(), new Rotation2d()));
        } else {
            marker.setPoses();
        }

        SmartDashboard.putBoolean("ObjectDetection/HasTarget", hasTarget());
    }
}
