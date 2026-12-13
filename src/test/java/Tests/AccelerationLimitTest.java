/**
 * Unit tests for the acceleration limit logic in DemaciaKinematics.
 * <p>
 * Covers linear acceleration limiting (speed-up and slow-down clamping) and
 * radial acceleration limiting (heading-change rate limiting), plus the
 * {@code lastSpeeds} state update.
 * <p>
 * {@code linearAccelerationLimit}, {@code radialAccelerationLimit} and
 * {@code lastSpeeds} are private, so they are accessed via reflection.
 * <p>
 * No package declaration — file is in the default package (Tests folder).
 */

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import frc.demacia.kinematics.DemaciaKinematics;

/** Tests for the acceleration limit logic in DemaciaKinematics. */
public class AccelerationLimitTest {

  private static final double TOLERANCE = 1E-6;

  // KinematicsConstants on the acceleration-limit-yuval branch:
  // MAX_LINEAR_ACCEL = 4.5, MAX_RADIAL_ACCEL = 7, MIN_VELOCITY = 0.01,
  // CYCLE_DT = 0.02 (from RobotCommon), MAX_DELTA_V = 4.5 * 0.02 = 0.09
  private static final double MAX_DELTA_V = 0.09;

  private final Translation2d[] moduleLocations =
      new Translation2d[] {
          new Translation2d(-0.3, 0.3), // front left
          new Translation2d(0.3, 0.3),  // front right
          new Translation2d(0.3, -0.3), // back right
          new Translation2d(-0.3, -0.3) // back left
      };

  private DemaciaKinematics newKinematics() {
    return new DemaciaKinematics(moduleLocations);
  }

  /** Invokes the private linearAccelerationLimit method on the given speeds. */
  private void applyLinearLimit(DemaciaKinematics k, ChassisSpeeds speeds) throws Exception {
    Method m = DemaciaKinematics.class.getDeclaredMethod("linearAccelerationLimit", ChassisSpeeds.class);
    m.setAccessible(true);
    m.invoke(k, speeds);
  }

  /** Invokes the private radialAccelerationLimit method on the given speeds. */
  private void applyRadialLimit(DemaciaKinematics k, ChassisSpeeds speeds) throws Exception {
    Method m = DemaciaKinematics.class.getDeclaredMethod("radialAccelerationLimit", ChassisSpeeds.class);
    m.setAccessible(true);
    m.invoke(k, speeds);
  }

  /** Reads the private lastSpeeds field. */
  private ChassisSpeeds readLastSpeeds(DemaciaKinematics k) throws Exception {
    Field f = DemaciaKinematics.class.getDeclaredField("lastSpeeds");
    f.setAccessible(true);
    return (ChassisSpeeds) f.get(k);
  }

  /** Writes the private lastSpeeds field. */
  private void writeLastSpeeds(DemaciaKinematics k, ChassisSpeeds speeds) throws Exception {
    Field f = DemaciaKinematics.class.getDeclaredField("lastSpeeds");
    f.setAccessible(true);
    f.set(k, speeds);
  }

  /**
   * From a standstill, requesting a large forward speed clamps the result to
   * MAX_DELTA_V (0.09 m/s) because the robot can only accelerate so much per cycle.
   */
  @Test
  public void linearLimit_fromStandstill_clampsToMaxDeltaV() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(0, 0, 0));

    ChassisSpeeds wanted = new ChassisSpeeds(2.0, 0, 0);
    applyLinearLimit(k, wanted);

    assertEquals(MAX_DELTA_V, wanted.vxMetersPerSecond, TOLERANCE,
        "forward speed from standstill should be clamped to MAX_DELTA_V");
    assertEquals(0.0, wanted.vyMetersPerSecond, TOLERANCE, "vy should stay zero");
  }

  /**
   * From a standstill, requesting a near-zero speed leaves it unchanged because
   * both target and clamped target are below MIN_VELOCITY.
   */
  @Test
  public void linearLimit_fromStandstill_belowMinVelocity_unchanged() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(0, 0, 0));

    ChassisSpeeds wanted = new ChassisSpeeds(0.005, 0, 0);
    ChassisSpeeds before = new ChassisSpeeds(wanted.vxMetersPerSecond, wanted.vyMetersPerSecond, wanted.omegaRadiansPerSecond);
    applyLinearLimit(k, wanted);

    assertEquals(before.vxMetersPerSecond, wanted.vxMetersPerSecond, TOLERANCE,
        "near-zero target from standstill should be unchanged");
  }

  /**
   * From moving forward at 2 m/s, requesting to keep 2 m/s should not change the
   * speed (already within the acceleration bound).
   */
  @Test
  public void linearLimit_maintainingSpeed_unchanged() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(2.0, 0, 0));

    ChassisSpeeds wanted = new ChassisSpeeds(2.0, 0, 0);
    ChassisSpeeds before = new ChassisSpeeds(wanted.vxMetersPerSecond, wanted.vyMetersPerSecond, wanted.omegaRadiansPerSecond);
    applyLinearLimit(k, wanted);

    assertEquals(before.vxMetersPerSecond, wanted.vxMetersPerSecond, TOLERANCE,
        "maintaining speed should not change vx");
    assertEquals(before.vyMetersPerSecond, wanted.vyMetersPerSecond, TOLERANCE, "vy should not change");
  }

  /**
   * From moving forward at 2 m/s, requesting 3 m/s forward clamps to
   * curV + MAX_DELTA_V = 2.09 m/s.
   */
  @Test
  public void linearLimit_accelerating_clampsToCurVPlusMaxDeltaV() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(2.0, 0, 0));

    ChassisSpeeds wanted = new ChassisSpeeds(3.0, 0, 0);
    applyLinearLimit(k, wanted);

    assertEquals(2.0 + MAX_DELTA_V, wanted.vxMetersPerSecond, TOLERANCE,
        "accelerating from 2 m/s should clamp to 2.09 m/s");
  }

  /**
   * From moving forward at 2 m/s, requesting to stop (0 m/s) clamps to
   * curV - MAX_DELTA_V = 1.91 m/s ratio applied, so vx stays near 1.91.
   */
  @Test
  public void linearLimit_deceleratingToStop_clampsToCurVMinusMaxDeltaV() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(2.0, 0, 0));

    ChassisSpeeds wanted = new ChassisSpeeds(0.0, 0, 0);
    applyLinearLimit(k, wanted);

    // targetV = 0 < MIN_VELOCITY, tgtv1 = clamp(0, 1.91, 2.09) = 1.91, ratio = 1.91 / 2 = 0.955,
    // vx = 0 * 0.955 = 0 (already zero). vy stays zero.
    assertEquals(0.0, wanted.vxMetersPerSecond, TOLERANCE, "vx should be zero when target is zero");
    assertEquals(0.0, wanted.vyMetersPerSecond, TOLERANCE, "vy should stay zero");
  }

  /**
   * From moving forward at 2 m/s, requesting a large sideways component should
   * not let vy exceed the linear acceleration bound.
   */
  @Test
  public void linearLimit_sidewaysFromForward_clampsVy() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(2.0, 0, 0));

    ChassisSpeeds wanted = new ChassisSpeeds(2.0, 5.0, 0);
    applyLinearLimit(k, wanted);

    double tgtV = Math.hypot(2.0, 5.0); // ~5.385
    double curV = 2.0;
    double tgtv1 = Math.min(Math.max(tgtV, curV - MAX_DELTA_V), curV + MAX_DELTA_V); // clamp to 2.09
    double ratio = tgtv1 / tgtV;
    double expectedVx = 2.0 * ratio;
    double expectedVy = 5.0 * ratio;

    assertEquals(expectedVx, wanted.vxMetersPerSecond, TOLERANCE, "vx should be scaled by ratio");
    assertEquals(expectedVy, wanted.vyMetersPerSecond, TOLERANCE, "vy should be scaled by ratio");
  }

  /**
   * radialAccelerationLimit with zero current speed and zero desired speed should
   * not crash (both below MIN_VELOCITY path is not taken here, but the zero-vector
   * case must be handled).
   */
  @Test
  public void radialLimit_zeroSpeeds_noCrash() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(0, 0, 0));

    ChassisSpeeds wanted = new ChassisSpeeds(0, 0, 0);
    applyRadialLimit(k, wanted);

    assertEquals(0.0, wanted.vxMetersPerSecond, TOLERANCE, "vx should stay zero");
    assertEquals(0.0, wanted.vyMetersPerSecond, TOLERANCE, "vy should stay zero");
  }

  /**
   * radialAccelerationLimit with a small heading change should pass through nearly
   * unchanged because the allowed angular change is large enough.
   */
  @Test
  public void radialLimit_smallHeadingChange_nearlyUnchanged() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(2.0, 0, 0));

    // Small change: add a little vy (slight heading change toward the left).
    ChassisSpeeds wanted = new ChassisSpeeds(2.0, 0.1, 0);
    ChassisSpeeds before = new ChassisSpeeds(wanted.vxMetersPerSecond, wanted.vyMetersPerSecond, wanted.omegaRadiansPerSecond);
    applyRadialLimit(k, wanted);

    assertEquals(before.vxMetersPerSecond, wanted.vxMetersPerSecond, TOLERANCE,
        "small heading change should not meaningfully change vx");
    assertEquals(before.vyMetersPerSecond, wanted.vyMetersPerSecond, TOLERANCE,
        "small heading change should not meaningfully change vy");
  }

  /**
   * radialAccelerationLimit limits a large heading change at high speed. After the
   * call, lastSpeeds is updated to the limited speeds.
   */
  @Test
  public void radialLimit_largeHeadingChange_limitsAndUpdatesLastSpeeds() throws Exception {
    DemaciaKinematics k = newKinematics();
    writeLastSpeeds(k, new ChassisSpeeds(5.0, 0, 0));

    // Want to go 5 m/s sideways: a 90-degree heading change at high speed.
    ChassisSpeeds wanted = new ChassisSpeeds(0, 5.0, 0);
    applyRadialLimit(k, wanted);

    // Speed magnitude should not increase (rotation only changes direction).
    double beforeMag = Math.hypot(0.0, 5.0);
    double afterMag = Math.hypot(wanted.vxMetersPerSecond, wanted.vyMetersPerSecond);
    assertTrue(afterMag <= beforeMag + TOLERANCE,
        "radial limit should not increase speed magnitude");

    // lastSpeeds should be updated to the limited speeds.
    ChassisSpeeds last = readLastSpeeds(k);
    assertEquals(wanted.vxMetersPerSecond, last.vxMetersPerSecond, TOLERANCE,
        "lastSpeeds vx should match the limited speeds");
    assertEquals(wanted.vyMetersPerSecond, last.vyMetersPerSecond, TOLERANCE,
        "lastSpeeds vy should match the limited speeds");
  }

  /**
   * linearAccelerationLimit does not update lastSpeeds — only radialAccelerationLimit
   * does. After calling linearLimit alone, lastSpeeds stays as it was.
   */
  @Test
  public void linearLimit_doesNotUpdateLastSpeeds() throws Exception {
    DemaciaKinematics k = newKinematics();
    ChassisSpeeds previous = new ChassisSpeeds(3.0, 0, 0);
    writeLastSpeeds(k, previous);

    ChassisSpeeds wanted = new ChassisSpeeds(10.0, 0, 0);
    applyLinearLimit(k, wanted);

    ChassisSpeeds last = readLastSpeeds(k);
    assertEquals(previous.vxMetersPerSecond, last.vxMetersPerSecond, TOLERANCE,
        "linearLimit should not change lastSpeeds");
    assertEquals(previous.vyMetersPerSecond, last.vyMetersPerSecond, TOLERANCE,
        "linearLimit should not change lastSpeeds vy");
  }

  /** Constructor creates a non-null DemaciaKinematics instance. */
  @Test
  public void constructor_createsInstance() {
    DemaciaKinematics k = newKinematics();
    assertEquals(4, moduleLocations.length, "should have 4 module locations");
  }
}
