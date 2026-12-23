package frc.demacia.path;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc.demacia.RobotPose.Estimation.DemaciaOdometry;

class OdometryTest {
    private SwerveModulePosition[] positions(double meters) {
        var positions = new SwerveModulePosition[4];
        for (int i = 0; i < positions.length; i++) {
            positions[i] = new SwerveModulePosition(meters, Rotation2d.kZero);
        }
        return positions;
    }

    @Test
    void integratesRobotRelativeMotionAcrossReset() {
        HAL.initialize(500, 0);
        var locations = new Translation2d[] {
            new Translation2d(.3, .3), new Translation2d(.3, -.3),
            new Translation2d(-.3, .3), new Translation2d(-.3, -.3)
        };
        var odometry = new DemaciaOdometry(positions(2), locations);
        var twist = odometry.updateOdometry(Rotation2d.kZero, positions(3));
        assertEquals(1, twist.dx, 1e-8);
        var start = new Pose2d(4, 2, Rotation2d.kCCW_90deg);
        odometry.resetPose(start, Rotation2d.kZero);
        var step = odometry.updateOdometry(Rotation2d.kZero, positions(4));
        assertEquals(start.exp(step), odometry.getOdometryPose());
        assertEquals(3, odometry.getOdometryPose().getY(), 1e-8);
        var turn = odometry.updateOdometry(Rotation2d.kCCW_90deg, positions(4));
        assertEquals(Math.PI / 2, turn.dtheta, 1e-8);
    }
}
