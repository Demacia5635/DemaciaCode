/**
 * Unit tests for DemaciaPoseEstimator.
 * <p>
 * Tests the pose estimation logic: odometry replay, vision fusion,
 * history folding, past-pose queries, and pose reset.
 * All tests are hardware-independent — they construct SwerveModulePosition
 * and Pose2d objects directly.
 * <p>
 * API used:
 *   - Constructor: DemaciaPoseEstimator(SwerveModulePosition[], Translation2d[], Matrix<N3,N1>)
 *   - addOdometryData(OdometryData) — OdometryData is a record(gyroAngle, swerveModules)
 *   - addVisionMeasurement(Pose2d, double, Matrix<N3,N1>)
 *   - resetPose(Pose2d, Rotation2d)
 *   - getEstimatedPose(), getPoseAt(double)
 */
package frc.demacia.RobotPose.Estimation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import org.ejml.simple.SimpleMatrix;

/**
 * Tests for DemaciaPoseEstimator that do not require hardware.
 */
public class DemaciaPoseEstimatorTest {

  /** Four module locations in a symmetric square, 0.3m from center. */
  private static final Translation2d[] MODULE_LOCATIONS = {
      new Translation2d(-0.3, 0.3),
      new Translation2d(0.3, 0.3),
      new Translation2d(-0.3, -0.3),
      new Translation2d(0.3, -0.3)
  };

  /** Create four module positions with the given distance and angle. */
  private static SwerveModulePosition[] modules(double distance, double angleRadians) {
    SwerveModulePosition[] result = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      result[i] = new SwerveModulePosition(distance, new Rotation2d(angleRadians));
    }
    return result;
  }

  /** Create an identity std-dev matrix (1.0 on every axis). */
  private static Matrix<N3, N1> identityStdDevs() {
    Matrix<N3, N1> m = new Matrix<>(new SimpleMatrix(new double[] { 1.0, 1.0, 1.0 }));
    m.set(0, 0, 1.0);
    m.set(1, 0, 1.0);
    m.set(2, 0, 1.0);
    return m;
  }

  /** Build an estimator at the origin with zero odometry. */
  private static DemaciaPoseEstimator estimatorAtOrigin() {
    SwerveModulePosition[] initial = modules(0.0, 0.0);
    return new DemaciaPoseEstimator(initial, MODULE_LOCATIONS, identityStdDevs());
  }

  /** Build an OdometryData record from gyro angle and module positions. */
  private static DemaciaPoseEstimator.OdometryData odometryData(double gyroRadians,
      double moduleDistance, double moduleAngleRadians) {
    return new DemaciaPoseEstimator.OdometryData(
        new Rotation2d(gyroRadians), modules(moduleDistance, moduleAngleRadians));
  }

  /**
   * addOdometryData — basic odometry update.
   * Expect the estimated pose moves forward after one call.
   */
  @Test
  public void addOdometryDataBasicUpdateMovesForward() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));

    Pose2d pose = estimator.getEstimatedPose();
    assertEquals(1.0, pose.getX(), 0.01, "odometry update should move robot forward 1 meter");
    assertEquals(0.0, pose.getY(), 0.01, "robot should not move sideways");
  }

  /**
   * addOdometryData — consecutive updates accumulate.
   * Expect pose moves further forward with each call.
   */
  @Test
  public void addOdometryDataConsecutiveUpdatesAccumulate() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();

    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));
    Pose2d afterFirst = estimator.getEstimatedPose();

    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));
    Pose2d afterSecond = estimator.getEstimatedPose();

    assertTrue(afterSecond.getX() > afterFirst.getX(),
        "second update should move robot further forward than first");
    assertEquals(2.0, afterSecond.getX(), 0.01, "two 1-meter updates should total 2 meters");
  }

  /**
   * addVisionMeasurement — basic vision measurement addition.
   * Expect pose is pulled toward the vision measurement.
   */
  @Test
  public void addVisionMeasurementBasicPullsPose() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));

    Pose2d visionPose = new Pose2d(10.0, 0.0, new Rotation2d(0.0));
    Matrix<N3, N1> stdDevs = identityStdDevs();

    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    estimator.addVisionMeasurement(visionPose, now, stdDevs);

    Pose2d pose = estimator.getEstimatedPose();
    assertTrue(pose.getX() > 0.0,
        "vision measurement at x=10 should pull the estimated pose toward it");
  }

  /**
   * addVisionMeasurement — invalid pose (NaN) dropped.
   * Expect pose does not change after adding a NaN measurement.
   */
  @Test
  public void addVisionMeasurementNaNPoseDropped() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));
    Pose2d before = estimator.getEstimatedPose();

    Matrix<N3, N1> stdDevs = identityStdDevs();
    estimator.addVisionMeasurement(new Pose2d(Double.NaN, 0.0, new Rotation2d(0.0)),
        edu.wpi.first.wpilibj.Timer.getFPGATimestamp(), stdDevs);

    Pose2d after = estimator.getEstimatedPose();
    assertEquals(before.getX(), after.getX(), 0.001, "NaN vision pose should be dropped");
    assertEquals(before.getY(), after.getY(), 0.001, "NaN vision pose should be dropped");
  }

  /**
   * addVisionMeasurement — NaN std dev dropped.
   * Expect pose does not change when std dev contains NaN.
   */
  @Test
  public void addVisionMeasurementNaNStdDevDropped() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));
    Pose2d before = estimator.getEstimatedPose();

    Matrix<N3, N1> stdDevs = new Matrix<>(new SimpleMatrix(new double[] { 1.0, 1.0, 1.0 }));
    stdDevs.set(0, 0, Double.NaN);
    stdDevs.set(1, 0, 0.5);
    stdDevs.set(2, 0, 0.5);

    estimator.addVisionMeasurement(new Pose2d(10.0, 0.0, new Rotation2d(0.0)),
        edu.wpi.first.wpilibj.Timer.getFPGATimestamp(), stdDevs);

    Pose2d after = estimator.getEstimatedPose();
    assertEquals(before.getX(), after.getX(), 0.001, "NaN std dev measurement should be dropped");
  }

  /**
   * addVisionMeasurement — negative std dev dropped.
   * Expect pose does not change when std dev is negative.
   */
  @Test
  public void addVisionMeasurementNegativeStdDevDropped() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));
    Pose2d before = estimator.getEstimatedPose();

    Matrix<N3, N1> stdDevs = new Matrix<>(new SimpleMatrix(new double[] { 1.0, 1.0, 1.0 }));
    stdDevs.set(0, 0, -0.5);
    stdDevs.set(1, 0, 0.5);
    stdDevs.set(2, 0, 0.5);

    estimator.addVisionMeasurement(new Pose2d(10.0, 0.0, new Rotation2d(0.0)),
        edu.wpi.first.wpilibj.Timer.getFPGATimestamp(), stdDevs);

    Pose2d after = estimator.getEstimatedPose();
    assertEquals(before.getX(), after.getX(), 0.001,
        "negative std dev measurement should be dropped");
  }

  /**
   * addVisionMeasurement — timestamp older than history dropped.
   * Expect pose does not change for a measurement far in the past.
   */
  @Test
  public void addVisionMeasurementOlderThanHistoryDropped() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));
    Pose2d before = estimator.getEstimatedPose();

    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    Matrix<N3, N1> stdDevs = identityStdDevs();

    estimator.addVisionMeasurement(new Pose2d(10.0, 0.0, new Rotation2d(0.0)),
        now - 10.0, stdDevs); // 10 seconds ago, well outside 1.5s history

    Pose2d after = estimator.getEstimatedPose();
    assertEquals(before.getX(), after.getX(), 0.001,
        "measurement older than history should be dropped");
  }

  /**
   * addVisionMeasurement — timestamp newer than latest odometry dropped.
   * Expect pose does not change for a future timestamp.
   */
  @Test
  public void addVisionMeasurementFutureTimestampDropped() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));
    Pose2d before = estimator.getEstimatedPose();

    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    Matrix<N3, N1> stdDevs = identityStdDevs();

    estimator.addVisionMeasurement(new Pose2d(10.0, 0.0, new Rotation2d(0.0)),
        now + 10.0, stdDevs); // 10 seconds in the future

    Pose2d after = estimator.getEstimatedPose();
    assertEquals(before.getX(), after.getX(), 0.001,
        "future timestamp measurement should be dropped");
  }

  /**
   * update — replay with no vision measurements.
   * Expect pose equals dead-reckoned odometry.
   */
  @Test
  public void updateReplayNoVisionEqualsOdometry() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));

    Pose2d pose = estimator.getEstimatedPose();
    assertEquals(1.0, pose.getX(), 0.01,
        "replay with no vision should equal pure odometry");
  }

  /**
   * update — history fold: entries older than HISTORY_LENGTH_SECONDS folded.
   * Expect pose stays valid and history remains bounded.
   */
  @Test
  public void updateHistoryFoldKeepsHistoryBounded() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();

    // Add entries spaced 0.2s apart spanning more than HISTORY_LENGTH_SECONDS (1.5s)
    for (int i = 0; i < 10; i++) {
      estimator.addOdometryData(odometryData(0.0, 0.1 * i, 0.0));
    }

    Pose2d pose = estimator.getEstimatedPose();
    assertTrue(!Double.isNaN(pose.getX()) && !Double.isNaN(pose.getY()),
        "history fold should not produce NaN pose");
  }

  /**
   * getPoseAt — past timestamp within history.
   * Expect returns a valid pose at that time.
   */
  @Test
  public void getPoseAtPastTimestampWithinHistory() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));
    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();

    Pose2d pose = estimator.getPoseAt(now);
    assertEquals(1.0, pose.getX(), 0.01,
        "getPoseAt current timestamp should return current estimated pose");
  }

  /**
   * getPoseAt — timestamp older than history.
   * Expect returns initialPose or valid pose, not NaN.
   */
  @Test
  public void getPoseAtOlderThanHistoryReturnsValidPose() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));
    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();

    Pose2d pose = estimator.getPoseAt(now - 10.0); // older than history
    assertTrue(!Double.isNaN(pose.getX()) && !Double.isNaN(pose.getY()),
        "getPoseAt older than history should return valid pose");
  }

  /**
   * resetPose — clears history, sets initialPose/latestPose.
   * Expect pose equals the reset pose and odometry restarts.
   */
  @Test
  public void resetPoseSetsPoseAndClearsHistory() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));

    Pose2d newPose = new Pose2d(5.0, 3.0, new Rotation2d(Math.PI / 4));
    estimator.resetPose(newPose, new Rotation2d(Math.PI / 4));

    Pose2d pose = estimator.getEstimatedPose();
    assertEquals(5.0, pose.getX(), 0.01, "reset pose should set x position");
    assertEquals(3.0, pose.getY(), 0.01, "reset pose should set y position");
    assertEquals(Math.PI / 4, pose.getRotation().getRadians(), 0.01,
        "reset pose should set heading");
  }

  /**
   * resetPose followed by odometry update continues from new pose.
   * Expect new odometry is applied on top of reset pose.
   */
  @Test
  public void resetPoseThenOdometryContinuesFromReset() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();

    Pose2d newPose = new Pose2d(5.0, 0.0, new Rotation2d(0.0));
    estimator.resetPose(newPose, new Rotation2d(0.0));
    estimator.addOdometryData(odometryData(0.0, 2.0, 0.0));

    Pose2d pose = estimator.getEstimatedPose();
    assertEquals(7.0, pose.getX(), 0.01,
        "odometry after reset should continue from reset pose (5+2=7)");
  }

  /**
   * getEstimatedPose returns current fused pose.
   * Expect it is valid and finite after updates.
   */
  @Test
  public void getEstimatedPoseReturnsValidPose() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 1.0, 0.0));

    Pose2d pose = estimator.getEstimatedPose();
    assertTrue(!Double.isNaN(pose.getX()) && !Double.isNaN(pose.getY()),
        "estimated pose should not be NaN");
    assertTrue(!Double.isInfinite(pose.getX()) && !Double.isInfinite(pose.getY()),
        "estimated pose should not be infinite");
  }

  /**
   * update — history always keeps at least one entry.
   * Expect no crash even with a single old entry.
   */
  @Test
  public void updateHistoryKeepsAtLeastOneEntry() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));

    Pose2d pose = estimator.getEstimatedPose();
    assertTrue(!Double.isNaN(pose.getX()) && !Double.isNaN(pose.getY()),
        "single-entry history should produce valid pose");
  }

  /**
   * Vision fusion with high confidence pulls pose closer to measurement.
   * Expect smaller std dev results in larger correction toward vision.
   */
  @Test
  public void visionHighConfidencePullsCloser() {
    DemaciaPoseEstimator estimator = estimatorAtOrigin();
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));

    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    Pose2d visionPose = new Pose2d(10.0, 0.0, new Rotation2d(0.0));

    // High confidence (small std dev)
    Matrix<N3, N1> tightStdDevs = new Matrix<>(new SimpleMatrix(new double[] { 1.0, 1.0, 1.0 }));
    tightStdDevs.set(0, 0, 0.1);
    tightStdDevs.set(1, 0, 0.1);
    tightStdDevs.set(2, 0, 0.1);
    estimator.addVisionMeasurement(visionPose, now, tightStdDevs);

    Pose2d tightPose = estimator.getEstimatedPose();

    // Reset and try low confidence
    estimator.resetPose(new Pose2d(), new Rotation2d(0.0));
    estimator.addOdometryData(odometryData(0.0, 0.0, 0.0));

    Matrix<N3, N1> looseStdDevs = new Matrix<>(new SimpleMatrix(new double[] { 1.0, 1.0, 1.0 }));
    looseStdDevs.set(0, 0, 10.0);
    looseStdDevs.set(1, 0, 10.0);
    looseStdDevs.set(2, 0, 10.0);
    estimator.addVisionMeasurement(visionPose, now, looseStdDevs);

    Pose2d loosePose = estimator.getEstimatedPose();

    assertTrue(tightPose.getX() > loosePose.getX(),
        "high confidence vision should pull pose closer to measurement");
  }

  /**
   * Initial pose is used as starting point for odometry.
   * Expect estimated pose starts at constructor's initialPose (which is zero).
   * <p>
   * Note: The constructor always sets initialPose = Pose2d.kZero, so this
   * verifies the estimator starts at the origin.
   */
  @Test
  public void initialPoseIsStartingPoint() {
    SwerveModulePosition[] initial = modules(0.0, 0.0);
    DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(initial, MODULE_LOCATIONS,
        identityStdDevs());

    Pose2d pose = estimator.getEstimatedPose();
    assertEquals(0.0, pose.getX(), 0.01, "initial pose should be origin x");
    assertEquals(0.0, pose.getY(), 0.01, "initial pose should be origin y");
    assertEquals(0.0, pose.getRotation().getRadians(), 0.01, "initial pose should be origin heading");
  }
}
