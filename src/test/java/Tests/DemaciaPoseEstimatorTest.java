/**
 * Unit tests for DemaciaPoseEstimator using only the public API.
 * <p>
 * Covers odometry-only pose estimation, vision fusion pulling the pose toward
 * measurements, invalid measurement dropping, getPoseAt interpolation, resetPose,
 * and state standard deviation configuration.
 * <p>
 * All tests are hardware-independent — they construct module positions, poses, and
 * matrices directly. No reflection or private members are used.
 * <p>
 * No package declaration — file is in the default package (Tests folder).
 */

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import org.ejml.simple.SimpleMatrix;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

/** Tests for DemaciaPoseEstimator using only the public API. */
public class DemaciaPoseEstimatorTest {

  private static final double TOLERANCE = 1E-9;

  private static final Translation2d MODULE_FL = new Translation2d(-0.3, 0.3);
  private static final Translation2d MODULE_FR = new Translation2d(0.3, 0.3);
  private static final Translation2d MODULE_BR = new Translation2d(0.3, -0.3);
  private static final Translation2d MODULE_BL = new Translation2d(-0.3, -0.3);

  private final Translation2d[] moduleLocations =
      new Translation2d[] {MODULE_FL, MODULE_FR, MODULE_BR, MODULE_BL};

  private static SwerveModulePosition[] zeroModules() {
    SwerveModulePosition[] modules = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      modules[i] = new SwerveModulePosition(0.0, new Rotation2d(0.0));
    }
    return modules;
  }

  private static Matrix<N3, N1> stateStd(double x, double y, double theta) {
    return new Matrix<>(new SimpleMatrix(new double[] {x, y, theta}));
  }

  /** Builds a fresh estimator with all modules at zero and low state std devs. */
  private frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator newEstimator() {
    return new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator(
        zeroModules(), moduleLocations, stateStd(0.3, 0.3, 0.1));
  }

  /** With zero motion and no vision, the estimated pose stays at the origin. */
  @Test
  public void estimatedPose_staysAtOriginWithNoMotion() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), zeroModules()));
    Pose2d pose = estimator.getEstimatedPose();
    assertEquals(0.0, pose.getX(), TOLERANCE, "x should stay at origin");
    assertEquals(0.0, pose.getY(), TOLERANCE, "y should stay at origin");
    assertEquals(0.0, pose.getRotation().getRadians(), TOLERANCE, "heading should stay at zero");
  }

  /** All modules drive forward 2 m with no heading change. Pose should move forward. */
  @Test
  public void estimatedPose_movesForward() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), moved));
    Pose2d pose = estimator.getEstimatedPose();
    assertTrue(pose.getX() > 1.0, "x should move forward when all modules drive forward");
    assertEquals(0.0, pose.getY(), TOLERANCE, "y should stay zero for straight-line motion");
  }

  /**
   * Vision measurement with low std dev pulls the pose toward the measured pose.
   * After odometry moves forward, a vision measurement at x=10 should pull x toward 10.
   */
  @Test
  public void visionMeasurement_pullsPoseTowardMeasurement() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), moved));
    double poseXBefore = estimator.getEstimatedPose().getX();

    // Vision measurement at x = 10 with tight std devs.
    estimator.addVisionMeasurement(new Pose2d(10.0, 0.0, new Rotation2d(0.0)), 1.0,
        stateStd(0.1, 0.1, 0.1));

    double poseXAfter = estimator.getEstimatedPose().getX();
    assertTrue(poseXAfter > poseXBefore, "vision should pull x toward the measurement");
    assertTrue(poseXAfter < 10.0, "vision should not jump all the way to the measurement");
  }

  /**
   * Vision measurement with infinite std dev on x means x is not measured,
   * so x should not be pulled toward the measurement.
   */
  @Test
  public void visionMeasurement_infiniteStdDev_xNotPulled() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), moved));
    double poseXBefore = estimator.getEstimatedPose().getX();

    // Infinite std dev on x: x is not measured.
    estimator.addVisionMeasurement(new Pose2d(10.0, 0.0, new Rotation2d(0.0)), 1.0,
        stateStd(Double.POSITIVE_INFINITY, 0.1, 0.1));

    double poseXAfter = estimator.getEstimatedPose().getX();
    assertEquals(poseXBefore, poseXAfter, TOLERANCE,
        "x should not change when its std dev is infinite");
  }

  /**
   * A NaN std dev makes the measurement invalid and it should be dropped,
   * leaving the pose unchanged.
   */
  @Test
  public void visionMeasurement_nanStdDev_isDropped() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), moved));
    Pose2d poseBefore = estimator.getEstimatedPose();

    estimator.addVisionMeasurement(new Pose2d(10.0, 0.0, new Rotation2d(0.0)), 1.0,
        stateStd(Double.NaN, 0.1, 0.1));

    Pose2d poseAfter = estimator.getEstimatedPose();
    assertEquals(poseBefore.getX(), poseAfter.getX(), TOLERANCE,
        "pose should not change when measurement std dev is NaN");
    assertEquals(poseBefore.getY(), poseAfter.getY(), TOLERANCE, "y should not change");
    assertEquals(poseBefore.getRotation().getRadians(),
        poseAfter.getRotation().getRadians(), TOLERANCE, "heading should not change");
  }

  /** getEstimatedPose returns a non-null pose after construction. */
  @Test
  public void getEstimatedPose_returnsNonNullPose() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    assertNotNull(estimator.getEstimatedPose(), "estimated pose should not be null");
  }

  /** resetPose sets the pose and clears history; subsequent odometry starts from the new pose. */
  @Test
  public void resetPose_clearsHistoryAndSetsPose() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), moved));
    double xBeforeReset = estimator.getEstimatedPose().getX();
    assertTrue(xBeforeReset > 0, "robot should have moved forward before reset");

    Pose2d newPose = new Pose2d(5.0, 5.0, new Rotation2d(Math.PI / 2));
    estimator.resetPose(newPose, new Rotation2d(Math.PI / 2));

    Pose2d afterReset = estimator.getEstimatedPose();
    assertEquals(5.0, afterReset.getX(), TOLERANCE, "reset should set x position");
    assertEquals(5.0, afterReset.getY(), TOLERANCE, "reset should set y position");
    assertEquals(Math.PI / 2, afterReset.getRotation().getRadians(), TOLERANCE,
        "reset should set heading");

    // Moving again after reset starts from the new pose.
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(Math.PI / 2), moved));
    Pose2d afterMove = estimator.getEstimatedPose();
    assertTrue(afterMove.getY() > 5.0,
        "moving forward after reset should increase y from the reset position");
  }

  /** setStateStd with zero on an axis means vision never changes that axis. */
  @Test
  public void setStateStd_zeroOnAxis_visionNeverChangesThatAxis() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    // Zero state std on x: vision never changes x.
    estimator.setStateStd(stateStd(0.0, 0.3, 0.1));

    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), moved));
    double poseXBefore = estimator.getEstimatedPose().getX();

    estimator.addVisionMeasurement(new Pose2d(100.0, 0.0, new Rotation2d(0.0)), 1.0,
        stateStd(0.1, 0.1, 0.1));

    double poseXAfter = estimator.getEstimatedPose().getX();
    assertEquals(poseXBefore, poseXAfter, TOLERANCE,
        "x should not change when state std on x is zero");
  }

  /** getPoseAt returns the latest pose for a timestamp newer than all samples. */
  @Test
  public void getPoseAt_newerThanLatest_returnsLatestPose() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    SwerveModulePosition[] moved = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = new SwerveModulePosition(2.0, new Rotation2d(0.0));
    }
    estimator.addOdometryData(
        new frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator.OdometryData(
            new Rotation2d(0.0), moved));
    Pose2d latest = estimator.getEstimatedPose();
    Pose2d atFuture = estimator.getPoseAt(999.0);
    assertEquals(latest.getX(), atFuture.getX(), TOLERANCE,
        "future timestamp should return the latest pose");
    assertEquals(latest.getY(), atFuture.getY(), TOLERANCE, "y should match latest pose");
  }

  /** Constructor accepts valid inputs and produces a non-null estimator. */
  @Test
  public void constructor_createsEstimator() {
    frc.demacia.RobotPose.Estimation.DemaciaPoseEstimator estimator = newEstimator();
    assertNotNull(estimator, "estimator should not be null");
    assertNotNull(estimator.getEstimatedPose(), "initial pose should not be null");
  }
}
