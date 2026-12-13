/**
 * Unit tests for DemaciaOdometry using only the public API.
 * <p>
 * Covers odometry updates (straight line, turning in place, arc turn),
 * per-module weight changes and their effect on the displacement average,
 * pose resets, and odometry pose retrieval.
 * <p>
 * All tests are hardware-independent — they construct module positions and
 * poses directly. No reflection or private members are used.
 * <p>
 * No package declaration — file is in the default package (Tests folder).
 */

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

/** Tests for DemaciaOdometry using only the public API. */
public class DemaciaOdometryTest {

  private static final double TOLERANCE = 1E-9;

  private static final Translation2d MODULE_FL = new Translation2d(-0.3, 0.3);
  private static final Translation2d MODULE_FR = new Translation2d(0.3, 0.3);
  private static final Translation2d MODULE_BR = new Translation2d(0.3, -0.3);
  private static final Translation2d MODULE_BL = new Translation2d(-0.3, -0.3);

  private final Translation2d[] moduleLocations =
      new Translation2d[] {MODULE_FL, MODULE_FR, MODULE_BR, MODULE_BL};

  /** Builds a fresh odometry with all modules at zero distance and zero angle. */
  private frc.demacia.RobotPose.Estimation.DemaciaOdometry newOdometry() {
    SwerveModulePosition[] initial = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      initial[i] = new SwerveModulePosition(0.0, new Rotation2d(0.0));
    }
    return new frc.demacia.RobotPose.Estimation.DemaciaOdometry(initial, moduleLocations);
  }

  /** All modules drive forward 2 m with no heading change. Expect dx > 0, dy ≈ 0, dtheta ≈ 0. */
  @Test
  public void updateOdometry_straightLine() {
    frc.demacia.RobotPose.Estimation.DemaciaOdometry odometry = newOdometry();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    var twist = odometry.updateOdometry(new Rotation2d(0.0), moved);
    assertTrue(twist.dx > 0, "dx should be positive when all modules move forward");
    assertEquals(0.0, twist.dy, TOLERANCE, "dy should be zero for straight-line motion");
    assertEquals(0.0, twist.dtheta, TOLERANCE, "dtheta should be zero with no heading change");
  }

  /** Gyro changes 0.5 rad while modules stay still. Expect dtheta ≈ 0.5, dx ≈ 0, dy ≈ 0. */
  @Test
  public void updateOdometry_turningInPlace() {
    frc.demacia.RobotPose.Estimation.DemaciaOdometry odometry = newOdometry();
    SwerveModulePosition[] still = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      still[i] = new SwerveModulePosition(0.0, new Rotation2d(0.0));
    }
    var twist = odometry.updateOdometry(new Rotation2d(0.5), still);
    assertEquals(0.5, twist.dtheta, TOLERANCE, "dtheta should equal the gyro change");
    assertEquals(0.0, twist.dx, TOLERANCE, "dx should be zero when turning in place");
    assertEquals(0.0, twist.dy, TOLERANCE, "dy should be zero when turning in place");
  }

  /** Modules at different angles drive an arc. Expect a non-zero, reasonable twist. */
  @Test
  public void updateOdometry_arcTurn() {
    frc.demacia.RobotPose.Estimation.DemaciaOdometry odometry = newOdometry();
    SwerveModulePosition[] arcModules = new SwerveModulePosition[4];
    arcModules[0] = new SwerveModulePosition(3.0, new Rotation2d(0.2));
    arcModules[1] = new SwerveModulePosition(3.0, new Rotation2d(-0.2));
    arcModules[2] = new SwerveModulePosition(3.0, new Rotation2d(0.2));
    arcModules[3] = new SwerveModulePosition(3.0, new Rotation2d(-0.2));
    var twist = odometry.updateOdometry(new Rotation2d(0.0), arcModules);
    assertTrue(Math.abs(twist.dx) > 1E-6, "arc turn should produce non-zero dx");
    assertTrue(Math.abs(twist.dtheta) < 1.0, "arc turn dtheta should be reasonable");
  }

  /**
   * Setting one module's weight to 1 makes only that module count in the
   * displacement average. Moving only that module should move the robot.
   */
  @Test
  public void changeModuleWeight_oneModuleCounts() {
    frc.demacia.RobotPose.Estimation.DemaciaOdometry odometry = newOdometry();
    odometry.changeModuleWeight(0, 1.0);

    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    moved[0] = new SwerveModulePosition(1.0, new Rotation2d(0.0)); // only module 0 moves
    for (int i = 1; i < 4; i++) {
      moved[i] = new SwerveModulePosition(0.0, new Rotation2d(0.0));
    }
    odometry.updateOdometry(new Rotation2d(0.0), moved);

    Pose2d pose = odometry.getOdometryPose();
    assertTrue(pose.getX() > 0.5, "moving module 0 with weight 1 should move the robot forward");
    assertEquals(0.0, pose.getY(), TOLERANCE, "no sideways motion expected");
  }

  /**
   * Setting one module's weight to 0 excludes it from the average. Moving only
   * that module should not move the robot.
   */
  @Test
  public void changeModuleWeight_zeroModuleNoEffect() {
    frc.demacia.RobotPose.Estimation.DemaciaOdometry odometry = newOdometry();
    odometry.changeModuleWeight(0, 0.0);

    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    moved[0] = new SwerveModulePosition(1.0, new Rotation2d(0.0)); // only module 0 moves
    for (int i = 1; i < 4; i++) {
      moved[i] = new SwerveModulePosition(0.0, new Rotation2d(0.0));
    }
    odometry.updateOdometry(new Rotation2d(0.0), moved);

    Pose2d pose = odometry.getOdometryPose();
    assertEquals(0.0, pose.getX(), TOLERANCE,
        "moving module 0 with weight 0 should not move the robot");
    assertEquals(0.0, pose.getY(), TOLERANCE, "no sideways motion expected");
  }

  /** resetPose sets the pose; the next update starts from the new heading. */
  @Test
  public void resetPoseSetsPoseAndHeading() {
    frc.demacia.RobotPose.Estimation.DemaciaOdometry odometry = newOdometry();
    Pose2d newPose = new Pose2d(1.0, 2.0, new Rotation2d(Math.PI / 4));
    Rotation2d resetAngle = new Rotation2d(Math.PI / 6);
    odometry.resetPose(newPose, resetAngle);

    Pose2d afterReset = odometry.getOdometryPose();
    assertEquals(1.0, afterReset.getX(), TOLERANCE, "reset should set x position");
    assertEquals(2.0, afterReset.getY(), TOLERANCE, "reset should set y position");
    assertEquals(Math.PI / 4, afterReset.getRotation().getRadians(), TOLERANCE,
        "reset should set heading");

    // Next update with gyro matching the reset angle should not change the heading.
    SwerveModulePosition[] still = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      still[i] = new SwerveModulePosition(0.0, new Rotation2d(0.0));
    }
    var twist = odometry.updateOdometry(resetAngle, still);
    assertEquals(0.0, twist.dtheta, TOLERANCE,
        "heading should not change when gyro matches reset angle");
    assertEquals(Math.PI / 4, odometry.getOdometryPose().getRotation().getRadians(), TOLERANCE,
        "pose heading should stay at reset heading");
  }

  /** After an update, getOdometryPose returns the internal pose. */
  @Test
  public void getOdometryPoseReturnsCurrentPose() {
    frc.demacia.RobotPose.Estimation.DemaciaOdometry odometry = newOdometry();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(1.0, new Rotation2d(0.0));
    }
    odometry.updateOdometry(new Rotation2d(0.0), moved);
    Pose2d pose = odometry.getOdometryPose();
    assertNotNull(pose, "odometry pose should not be null");
    assertEquals(1.0, pose.getX(), TOLERANCE, "pose x should equal forward distance");
    assertEquals(0.0, pose.getY(), TOLERANCE, "pose y should be zero");
    assertEquals(0.0, pose.getRotation().getRadians(), TOLERANCE, "pose heading should be zero");
  }
}
