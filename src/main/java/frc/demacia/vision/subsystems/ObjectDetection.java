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

    private Optional<Translation2d> cameraRelativeTarget = Optional.empty();
    private Optional<Translation2d> robotRelativeTarget = Optional.empty();
    private Optional<Translation2d> fieldRelativeTarget = Optional.empty();

    public ObjectDetection() {
        SmartDashboard.setDefaultBoolean("ObjectDetection/UseCentimeters", DEFAULT_USE_CENTIMETERS);
        SmartDashboard.putString("ObjectDetection/GamePiece", GAME_PIECE_NAME);
        SmartDashboard.putData("ObjectDetection/Field", field);
    }

    private Pose2d getEstimatedRobotPose() {
        return RobotPose.getInstance().getEstimatedPose();
    }

    public boolean hasTarget() {
        return fieldRelativeTarget.isPresent();
    }

    public Optional<Translation2d> getCameraRelativeTargetPosition() {
        return cameraRelativeTarget;
    }

    public Optional<Translation2d> getRobotRelativeTargetPosition() {
        return robotRelativeTarget;
    }

    public Optional<Translation2d> getFieldRelativeTargetPosition() {
        return fieldRelativeTarget;
    }


    private static Translation2d convertCameraToRobotPosition(Translation2d cameraRelativePosition) {
        return CAMERA_OFFSET.plus(cameraRelativePosition.rotateBy(CAMERA_YAW));
    }

    private static Translation2d convertRobotToFieldPosition(Translation2d robotRelativePosition, Pose2d robotPose) {
        return robotPose.getTranslation().plus(robotRelativePosition.rotateBy(robotPose.getRotation()));
    }

    private static void publishRelativeTargetMeasurements(String origin, Optional<Translation2d> target, double scale) {
        String key = "ObjectDetection/" + origin + "/";
        Translation2d point = target.orElse(Translation2d.kZero);

        SmartDashboard.putNumber(key + "Distance", target.isPresent() ? point.getNorm() * scale : -1);
        SmartDashboard.putNumber(key + "Forward", point.getX() * scale);
        SmartDashboard.putNumber(key + "Left", point.getY() * scale);
    }
    private static final String TRACKING = "Tracking";
    private static String validateDetectionFrame(double[] data, long timestamp, double age) {
        if (timestamp == 0) {
            return "No data on /" + CAMERA_NAME + "/llpython";
        }
        if (!Double.isFinite(age) || age < 0) {
            return "Invalid timestamp or latency";
        }
        if (age > MAX_AGE_SECONDS) {
            return "Stale frame";
        }
        if (data.length < 8) {
            return "Short array: " + data.length;
        }
        if (data[0] == 0) {
            return "No target";
        }
        if (data[7] != 2) {
            return "Expected llpython v2, received " + data[7];
        }
        if (data[0] != 1 || !Double.isFinite(data[5]) || !Double.isFinite(data[6]) || data[5] <= 0) {
            return "Invalid target coordinates or flag";
        }
        return TRACKING;
    }
    @Override
    public void periodic() {
        var frame = frames.getAtomic();

        double latencyMs = LimelightHelpers.getLatency_Capture(CAMERA_NAME)
            + LimelightHelpers.getLatency_Pipeline(CAMERA_NAME);
        double captureTime = frame.timestamp * 1e-6 - latencyMs * 1e-3;
        double age = Timer.getFPGATimestamp() - captureTime;

        // llpython v2 slots 5 and 6 are forward and left in meters.
        String status = validateDetectionFrame(frame.value, frame.timestamp, age);
        SmartDashboard.putString("ObjectDetection/Status", status);
        SmartDashboard.putNumber("ObjectDetection/FrameAgeMs", frame.timestamp == 0 ? -1 : age * 1000);
        SmartDashboard.putNumberArray("ObjectDetection/RawFrame", frame.value);

        cameraRelativeTarget = TRACKING.equals(status)
            ? Optional.of(new Translation2d(frame.value[5], frame.value[6]))
            : Optional.empty();

        robotRelativeTarget = cameraRelativeTarget.map(ObjectDetection::convertCameraToRobotPosition);

        boolean useCentimeters = SmartDashboard.getBoolean("ObjectDetection/UseCentimeters", DEFAULT_USE_CENTIMETERS);
        double displayScale = useCentimeters ? 100.0 : 1.0;

        SmartDashboard.putString("ObjectDetection/Units", useCentimeters ? "cm" : "m");
        publishRelativeTargetMeasurements("Camera", cameraRelativeTarget, displayScale);
        publishRelativeTargetMeasurements("Robot", robotRelativeTarget, displayScale);

        fieldRelativeTarget = robotRelativeTarget.map(target -> convertRobotToFieldPosition(
            target,
            RobotPose.getInstance().getEstimatedPoseAt(captureTime)
        ));

        field.setRobotPose(getEstimatedRobotPose());
        var marker = field.getObject(GAME_PIECE_NAME);

        if (fieldRelativeTarget.isPresent()) {
            marker.setPose(new Pose2d(fieldRelativeTarget.get(), new Rotation2d()));
        } else {
            marker.setPoses();
        }

        SmartDashboard.putBoolean("ObjectDetection/HasTarget", hasTarget());
    }
}
