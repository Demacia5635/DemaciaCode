package frc.demacia.vision;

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

    private static final String CAMERA_NAME = "limelight";

    // Robot coordinates in meters: forward and left are positive.
    private static final Translation2d CAMERA_OFFSET = new Translation2d(-0.36, -0.23);
    private static final Rotation2d CAMERA_YAW = Rotation2d.fromDegrees(0);
    private static final double PITCH = Math.toRadians(20);

    private static final double FX = 320 / Math.tan(Math.toRadians(62.5 / 2));
    private static final double FY = 240 / Math.tan(Math.toRadians(48.9 / 2));

    private static final double MAX_AGE_SECONDS = 0.25;

    private final DoubleArraySubscriber frames = NetworkTableInstance.getDefault()
        .getTable(CAMERA_NAME)
        .getDoubleArrayTopic("llpython")
        .subscribe(new double[0], PubSubOption.keepDuplicates(true));

    private final Field2d field = new Field2d();

    private Optional<Translation2d> cameraBall = Optional.empty();
    private Optional<Translation2d> robotBall = Optional.empty();
    private Optional<Translation2d> fieldBall = Optional.empty();

    public ObjectDetection() {
        SmartDashboard.putData("ObjectDetection/Field", field);
    }

    public Pose2d getRobotPose() {
        return RobotPose.getInstance().getEstimatedPose();
    }

    public boolean hasTarget() {
        return fieldBall.isPresent();
    }

    public Optional<Translation2d> getBallRelativeToCamera() {
        return cameraBall;
    }

    public Optional<Translation2d> getBallRelativeToRobot() {
        return robotBall;
    }

    public Optional<Translation2d> getBallFieldPosition() {
        return fieldBall;
    }

    static Optional<Translation2d> decode(double[] data) {
        // llpython sends detection, horizontal distance in cm, cx, cy, width, height, area, spare.
        if (data.length < 4
                || data[0] != 1
                || !Double.isFinite(data[1])
                || data[1] <= 0
                || !(data[2] >= 0 && data[2] < 640 && data[3] >= 0 && data[3] < 480)) {
            return Optional.empty();
        }

        double left = (320 - data[2]) / FX;
        double down = (data[3] - 240) / FY;
        double forward = Math.cos(PITCH) - down * Math.sin(PITCH);

        return Optional.of(new Translation2d(
            data[1] / 100.0,
            new Rotation2d(forward, left)
        ));
    }

    static Translation2d toRobot(Translation2d ball) {
        return CAMERA_OFFSET.plus(ball.rotateBy(CAMERA_YAW));
    }

    static Translation2d toField(Translation2d ball, Pose2d pose) {
        return pose.getTranslation().plus(ball.rotateBy(pose.getRotation()));
    }

    @Override
    public void periodic() {
        var frame = frames.getAtomic();

        double latencyMs = LimelightHelpers.getLatency_Capture(CAMERA_NAME)
            + LimelightHelpers.getLatency_Pipeline(CAMERA_NAME);
        double captureTime = frame.timestamp * 1e-6 - latencyMs * 1e-3;
        double age = Timer.getFPGATimestamp() - captureTime;

        cameraBall = frame.timestamp > 0 && age >= 0 && age <= MAX_AGE_SECONDS
            ? decode(frame.value)
            : Optional.empty();

        robotBall = cameraBall.map(ObjectDetection::toRobot);
        fieldBall = robotBall.map(ball -> toField(
            ball,
            RobotPose.getInstance().getEstimatedPoseAt(captureTime)
        ));

        field.setRobotPose(getRobotPose());
        var marker = field.getObject("Ball");

        if (fieldBall.isPresent()) {
            marker.setPose(new Pose2d(fieldBall.get(), new Rotation2d()));
        } else {
            marker.setPoses();
        }

        SmartDashboard.putBoolean("ObjectDetection/HasTarget", hasTarget());
    }
}
