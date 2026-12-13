/**
 * Unit tests for WPILib swerve kinematics.
 * <p>
 * Covers converting chassis speeds to swerve module states and back,
 * round-trip consistency, and zero-speed behavior using
 * {@link edu.wpi.first.math.kinematics.SwerveDriveKinematics}.
 * <p>
 * All methods tested are public — no reflection or private members are used.
 * <p>
 * No package declaration — file is in the default package (Tests folder).
 */

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/** Tests for WPILib SwerveDriveKinematics. */
public class SwerveKinematicsTest {

  private static final double TOLERANCE = 1E-6;

  private static final Translation2d[] moduleLocations =
      new Translation2d[] {
          new Translation2d(-0.3, 0.3), // front left
          new Translation2d(0.3, 0.3),  // front right
          new Translation2d(0.3, -0.3), // back right
          new Translation2d(-0.3, -0.3) // back left
      };

  private SwerveDriveKinematics newKinematics() {
    return new SwerveDriveKinematics(moduleLocations);
  }

  /** Constructor creates a non-null kinematics instance. */
  @Test
  public void constructor_createsInstance() {
    SwerveDriveKinematics kinematics = newKinematics();
    assertNotNull(kinematics, "kinematics should not be null");
  }

  /**
   * Zero chassis speeds produce zero module states for all modules.
   */
  @Test
  public void toSwerveModuleStates_zeroSpeeds_zeroModuleStates() {
    SwerveDriveKinematics kinematics = newKinematics();
    ChassisSpeeds zero = new ChassisSpeeds(0, 0, 0);

    SwerveModuleState[] states = kinematics.toSwerveModuleStates(zero);

    assertEquals(4, states.length, "should return 4 module states");
    for (SwerveModuleState state : states) {
      assertEquals(0.0, state.speedMetersPerSecond, TOLERANCE,
          "module speed should be zero for zero chassis speeds");
    }
  }

  /**
   * Forward chassis speed produces the same forward speed at every module
   * (no rotation, so all modules move at the same speed).
   */
  @Test
  public void toSwerveModuleStates_forward_only_forwardSpeed() {
    SwerveDriveKinematics kinematics = newKinematics();
    ChassisSpeeds forward = new ChassisSpeeds(2.0, 0, 0);

    SwerveModuleState[] states = kinematics.toSwerveModuleStates(forward);

    for (SwerveModuleState state : states) {
      assertEquals(2.0, state.speedMetersPerSecond, TOLERANCE,
          "every module should move forward at 2 m/s");
    }
  }

  /**
   * Pure rotation produces the same speed magnitude at every module (all modules
   * are the same distance from center).
   */
  @Test
  public void toSwerveModuleStates_rotation_only_equalSpeedMagnitude() {
    SwerveDriveKinematics kinematics = newKinematics();
    ChassisSpeeds rotate = new ChassisSpeeds(0, 0, 1.0);

    SwerveModuleState[] states = kinematics.toSwerveModuleStates(rotate);

    double firstSpeed = Math.abs(states[0].speedMetersPerSecond);
    for (SwerveModuleState state : states) {
      assertEquals(firstSpeed, Math.abs(state.speedMetersPerSecond), TOLERANCE,
          "all modules should have equal speed magnitude for pure rotation");
    }
  }

  /**
   * Converting chassis speeds to module states and back to chassis speeds should
   * return approximately the original speeds (round-trip consistency).
   */
  @Test
  public void roundTrip_consistent() {
    SwerveDriveKinematics kinematics = newKinematics();
    ChassisSpeeds wanted = new ChassisSpeeds(1.5, 0.5, 0.7);

    SwerveModuleState[] states = kinematics.toSwerveModuleStates(wanted);
    ChassisSpeeds back = kinematics.toChassisSpeeds(states);

    assertEquals(wanted.vxMetersPerSecond, back.vxMetersPerSecond, TOLERANCE,
        "vx should survive round-trip");
    assertEquals(wanted.vyMetersPerSecond, back.vyMetersPerSecond, TOLERANCE,
        "vy should survive round-trip");
    assertEquals(wanted.omegaRadiansPerSecond, back.omegaRadiansPerSecond, TOLERANCE,
        "omega should survive round-trip");
  }

  /** toChassisSpeeds with zero module states returns zero chassis speeds. */
  @Test
  public void toChassisSpeeds_zeroStates_zeroSpeeds() {
    SwerveDriveKinematics kinematics = newKinematics();
    SwerveModuleState[] zeroStates = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      zeroStates[i] = new SwerveModuleState(0.0, new Rotation2d(0.0));
    }

    ChassisSpeeds back = kinematics.toChassisSpeeds(zeroStates);

    assertEquals(0.0, back.vxMetersPerSecond, TOLERANCE, "vx should be zero");
    assertEquals(0.0, back.vyMetersPerSecond, TOLERANCE, "vy should be zero");
    assertEquals(0.0, back.omegaRadiansPerSecond, TOLERANCE, "omega should be zero");
  }
}
