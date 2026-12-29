package frc.demacia.RobotPose.Estimation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

/** Keeps Demacia's wheel integration and derives heading changes from the modules alone. */
public final class NoGyroOdometry extends DemaciaOdometry {
    private final SwerveDriveKinematics kinematics;
    private final SwerveModulePosition[] previousPositions;

    public NoGyroOdometry(SwerveModulePosition[] initialModulePositions, Translation2d[] moduleLocations) {
        super(initialModulePositions, moduleLocations);
        kinematics = new SwerveDriveKinematics(moduleLocations);
        previousPositions = kinematics.copy(initialModulePositions);
    }

    @Override
    public Twist2d updateOdometry(Rotation2d ignoredGyroAngle, SwerveModulePosition[] modulePositions) {
        double turn = kinematics.toTwist2d(previousPositions, modulePositions).dtheta;
        Rotation2d heading = getOdometryPose().getRotation().plus(Rotation2d.fromRadians(turn));
        kinematics.copyInto(modulePositions, previousPositions);
        return super.updateOdometry(heading, modulePositions);
    }

    @Override
    void setLastModulePositions(SwerveModulePosition[] modulePositions) {
        super.setLastModulePositions(modulePositions);
        kinematics.copyInto(modulePositions, previousPositions);
    }

    @Override
    public void resetPose(Pose2d newPose, Rotation2d ignoredGyroAngle) {
        // The wheel-derived heading is already in field coordinates, so keep the offset zero.
        super.resetPose(newPose, newPose.getRotation());
    }
}
