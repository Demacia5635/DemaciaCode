// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.demacia.RobotPose.Estimation;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Swerve odometry: turns gyro + module encoder readings into how far the robot moved since
 * the last update.
 *
 * <p>Differences from WPILib's {@code SwerveDriveOdometry}:
 * <ul>
 * <li>Each wheel's direction includes steering and chassis rotation. Consecutive
 * intervals help estimate how its signed travel was distributed over the turn.</li>
 * <li>The robot displacement is a weighted average of the module displacements, and the
 * weights can be changed at runtime with {@link #changeModuleWeight} (e.g. to trust a
 * slipping module less).</li>
 * <li>The heading always comes from the gyro, never from the wheels.</li>
 * </ul>
 *
 * <p>This class only does odometry. {@link DemaciaPoseEstimator} owns it and uses the twist
 * returned by {@link #updateOdometry} each loop.
 */
public class DemaciaOdometry {

    /** Pure-odometry pose (no vision). */
    private Pose2d pose;
    /** Field heading minus raw gyro reading, set on reset so the reset heading is kept. */
    private Rotation2d gyroOffset = Rotation2d.kZero;
    /** Module readings from the previous update, to get this loop's change. */
    private SwerveModulePosition[] lastModulePositions;
    private final double[] previousDistance;
    private final double[] previousSweep;
    private final double[] olderDistance;
    private final double[] olderSweep;
    private int historySize;
    /** Each module's weight in the displacement average; always sums to 1. Starts equal. */
    private double[] modulesWeights;
    /** Module locations relative to the robot centre (meters). */
    private final Translation2d[] moduleLocations;

    private Field2d odometryField;

    /**
     * @param initialModulePositions Module readings right now, so the first update only counts
     *                               motion from this point.
     * @param moduleLocations        Module positions relative to the robot center (meters),
     *                               same order as the module readings.
     */
    public DemaciaOdometry(SwerveModulePosition[] initialModulePositions, Translation2d[] moduleLocations) {
        this.moduleLocations = moduleLocations;
        this.lastModulePositions = new SwerveModulePosition[initialModulePositions.length];
        this.modulesWeights = new double[initialModulePositions.length];
        previousDistance = new double[initialModulePositions.length];
        previousSweep = new double[initialModulePositions.length];
        olderDistance = new double[initialModulePositions.length];
        olderSweep = new double[initialModulePositions.length];

        for (int i = 0; i < initialModulePositions.length; i++) {
            lastModulePositions[i] = initialModulePositions[i].copy();
            modulesWeights[i] = 1.0 / initialModulePositions.length;
        }
        this.pose = Pose2d.kZero;

        odometryField = new Field2d();
        
        SmartDashboard.putData("odometry/odometryField", odometryField);
    }

    /**
     * Integrate each wheel in the robot frame fixed at the start of the sample.
     * Remove the module's rotation about the center, then convert the resulting
     * displacement into the body twist used by the estimator for replay.
     *
     * @param gyroAngle raw gyro heading at the module measurement time
     * @param modulePositions signed cumulative travel and robot-relative steering
     * @return motion of the robot center, in meters and radians
     */
    public Twist2d updateOdometry(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
        Rotation2d turn = gyroAngle.plus(gyroOffset).minus(pose.getRotation());
        double dx = 0;
        double dy = 0;
        for (int i = 0; i < modulePositions.length; i++) {
            SwerveModulePosition start = lastModulePositions[i];
            SwerveModulePosition end = modulePositions[i];
            double distance = end.distanceMeters - start.distanceMeters;
            // Unwrap steering and yaw separately before combining the two rotations.
            double sweep = end.angle.minus(start.angle).getRadians() + turn.getRadians();
            double half = 0.5 * sweep;
            double mid = start.angle.getRadians() + half;
            double cos = Math.cos(mid);
            double sin = Math.sin(mid);
            double along = distance * (half == 0.0 ? 1.0 : Math.sin(half) / half);
            double across = lateralCorrection(i, distance, sweep);

            Translation2d r = moduleLocations[i];
            Translation2d spin = r.rotateBy(turn).minus(r);
            dx += (along * cos - across * sin - spin.getX()) * modulesWeights[i];
            dy += (along * sin + across * cos - spin.getY()) * modulesWeights[i];

            olderDistance[i] = previousDistance[i];
            olderSweep[i] = previousSweep[i];
            previousDistance[i] = distance;
            previousSweep[i] = sweep;
            lastModulePositions[i] = end.copy();
        }
        historySize = Math.min(2, historySize + 1);

        Twist2d twist = Pose2d.kZero.log(new Pose2d(dx, dy, turn));
        pose = pose.exp(twist);
        odometryField.setRobotPose(pose);
        return twist;
    }

    /**
     * Leading transverse term of the integral of wheel direction over signed travel.
     * For smooth motion and evenly spaced samples the midpoint expansion gives
     * (s'' * angle' - s' * angle'') / 12, with time measured in sample intervals.
     * Use first or second order backward differences of the interval increments.
     * Bound it by the largest lateral projection for a monotone sweep without reversal.
     */
    private double lateralCorrection(int i, double distance, double sweep) {
        if (historySize == 0 || distance == 0 || sweep == 0) {
            return 0;
        }
        double cross = distance * previousSweep[i] - sweep * previousDistance[i];
        double correction = cross / 12.0;
        if (historySize == 2) {
            double olderCross = distance * olderSweep[i] - sweep * olderDistance[i];
            correction = (4 * cross - olderCross) / 24.0;
        }

        double limit = Math.abs(distance) * Math.sin(0.5 * Math.min(Math.abs(sweep), Math.PI));
        return MathUtil.clamp(correction, -limit, limit);
    }

    void setLastModulePositions(SwerveModulePosition[] modulePositions) {
        historySize = 0;
        for (int i = 0; i < lastModulePositions.length; i++) {
            lastModulePositions[i] = modulePositions[i].copy();
        }
    }

    /**
     * Resets the pose. The gyro reading at the moment of the reset is needed so the new
     * heading is kept on the next update instead of being replaced by the raw gyro.
     *
     * @param newPose   The new field pose.
     */
    public void resetPose(Pose2d newPose, Rotation2d angle) {
        this.pose = newPose;
        this.gyroOffset = newPose.getRotation().minus(angle);
        historySize = 0;
        odometryField.setRobotPose(pose);
    }

    /** @return The pure-odometry pose (no vision corrections). */
    public Pose2d getOdometryPose() {
        return this.pose;
    }

    /**
     * Sets a module's weight in the robot-displacement average, then renormalizes every
     * other module's weight so the full array still sums to 1. 
     *
     * @param index     The index of the module whose weight is being changed.
     * @param newWeight The new weight for that module, clamped to [0, 1].
     */
    public void changeModuleWeight(int index, double newWeight) {
        double clampedNewWeight = MathUtil.clamp(newWeight, 0, 1);

        double remainingWeightSum = 0;
        for (int i = 0; i < modulesWeights.length; i++) {
            if (i != index) {
                remainingWeightSum += modulesWeights[i];
            }
        }

        double weightToDistribute = 1.0 - clampedNewWeight;
        modulesWeights[index] = clampedNewWeight;

        for (int i = 0; i < modulesWeights.length; i++) {
            if (i != index) {
                modulesWeights[i] = remainingWeightSum > 0
                        ? (modulesWeights[i] / remainingWeightSum) * weightToDistribute
                        : weightToDistribute / (modulesWeights.length - 1);
            }
        }
    }
}
