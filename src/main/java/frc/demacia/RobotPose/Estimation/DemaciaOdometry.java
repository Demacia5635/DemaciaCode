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

/** Adapts WPILib odometry to the incremental twists used by DemaciaPoseEstimator. */
public class DemaciaOdometry {
    private final SwerveDriveOdometry odometry;
    private final Field2d odometryField = new Field2d();
    private final SwerveModulePosition[] lastPositions;

    public DemaciaOdometry(SwerveModulePosition[] initialModulePositions, Translation2d[] moduleLocations) {
        odometry = new SwerveDriveOdometry(new SwerveDriveKinematics(moduleLocations),
                Rotation2d.kZero, initialModulePositions);
        lastPositions = new SwerveModulePosition[initialModulePositions.length];
        savePositions(initialModulePositions);
        SmartDashboard.putData("odometry/odometryField", odometryField);
    }

    private void savePositions(SwerveModulePosition[] positions) {
        for (int i = 0; i < positions.length; i++) {
            lastPositions[i] = positions[i].copy();
        }
    }

    public Twist2d updateOdometry(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
        Pose2d previous = odometry.getPoseMeters();
        Pose2d current = odometry.update(gyroAngle, modulePositions);
        savePositions(modulePositions);
        odometryField.setRobotPose(current);
        return previous.log(current);
    }

    public void resetPose(Pose2d newPose, Rotation2d angle) {
        odometry.resetPosition(angle, lastPositions, newPose);
        odometryField.setRobotPose(newPose);
    }

    public Pose2d getOdometryPose() {
        return odometry.getPoseMeters();
    }
}
