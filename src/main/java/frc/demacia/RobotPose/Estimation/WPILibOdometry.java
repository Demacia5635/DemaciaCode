package frc.demacia.RobotPose.Estimation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** Adapts WPILib's swerve odometry to the twist history used by DemaciaPoseEstimator. */
public final class WPILibOdometry {
    private final SwerveDriveKinematics kinematics;
    private final SwerveDriveOdometry odometry;
    private final SwerveModulePosition[] lastModulePositions;
    private final Field2d odometryField = new Field2d();
    private Rotation2d lastGyroAngle = Rotation2d.kZero;

    public WPILibOdometry(SwerveModulePosition[] initialModulePositions, Translation2d[] moduleLocations) {
        kinematics = new SwerveDriveKinematics(moduleLocations);
        lastModulePositions = kinematics.copy(initialModulePositions);
        odometry = new SwerveDriveOdometry(kinematics, lastGyroAngle, initialModulePositions);
        SmartDashboard.putData("odometry/odometryField", odometryField);
    }

    public Twist2d updateOdometry(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
        Pose2d previous = odometry.getPoseMeters();
        Pose2d current = odometry.update(gyroAngle, modulePositions);
        lastGyroAngle = gyroAngle;
        kinematics.copyInto(modulePositions, lastModulePositions);
        odometryField.setRobotPose(current);
        // Replay needs robot-relative motion, including the turn during this sample.
        return previous.log(current);
    }

    void setLastModulePositions(SwerveModulePosition[] modulePositions) {
        kinematics.copyInto(modulePositions, lastModulePositions);
        odometry.resetPosition(lastGyroAngle, lastModulePositions, odometry.getPoseMeters());
    }

    public void resetPose(Pose2d newPose, Rotation2d angle) {
        lastGyroAngle = angle;
        odometry.resetPosition(angle, lastModulePositions, newPose);
        odometryField.setRobotPose(newPose);
    }

    public Pose2d getOdometryPose() {
        return odometry.getPoseMeters();
    }

    /** Returns the live WPILib instance. Use this adapter for updates and resets. */
    public SwerveDriveOdometry getOdometry() {
        return odometry;
    }
}
