package frc.demacia.vision.subsystems;

import static frc.demacia.vision.constants.ObjectDetectionConstants.*;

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
        // llpython v2: valid, cm, cx, cy, diameterPx, forwardMeters, leftMeters, version.
        if (data.length != 8 || data[0] != 1 || data[7] != 2) {
            return Optional.empty();
        }

        double forward = data[5];
        double left = data[6];

        if (!Double.isFinite(forward) || !Double.isFinite(left) || forward <= 0) {
            return Optional.empty();
        }

        return Optional.of(new Translation2d(forward, left));
    }

    static Translation2d toRobot(Translation2d target) {
        return CAMERA_OFFSET.plus(target.rotateBy(CAMERA_YAW));
    }

    static Translation2d toField(Translation2d target, Pose2d pose) {
        return pose.getTranslation().plus(target.rotateBy(pose.getRotation()));
    }

    private static void publishRelative(String origin, Optional<Translation2d> target) {
        String key = "ObjectDetection/" + origin + "/";
        Translation2d point = target.orElse(Translation2d.kZero);

        // Clear stale coordinates and mark missing range with -1.
        SmartDashboard.putNumber(key + "DistanceCm", target.isPresent() ? point.getNorm() * 100 : -1);
        SmartDashboard.putNumber(key + "ForwardCm", point.getX() * 100);
        SmartDashboard.putNumber(key + "LeftCm", point.getY() * 100);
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

        publishRelative("Camera", cameraTarget);
        publishRelative("Robot", robotTarget);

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
