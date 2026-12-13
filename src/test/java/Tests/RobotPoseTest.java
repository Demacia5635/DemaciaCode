/**
 * Unit tests for the RobotPose singleton.
 * <p>
 * Note: RobotPose is a singleton that requires hardware initialization via
 * Chassis.getInstance(). Most tests cannot be run without a real robot.
 * This test class verifies only the behavior that is hardware-independent.
 * <p>
 * No package declaration — file is in the default package (Tests folder).
 */

import static org.junit.jupiter.api.Assertions.assertNull;

import org.junit.jupiter.api.Test;

import frc.demacia.RobotPose.RobotPose;

/** Tests for RobotPose that do not require hardware. */
public class RobotPoseTest {

  /**
   * Verifies that getInstance() returns null before initialize() has been called.
   * <p>
   * This test works without hardware because it only checks the static instance field,
   * which is null before the first call to initialize().
   */
  @Test
  public void getInstanceReturnsNullBeforeInitialize() {
    assertNull(RobotPose.getInstance(),
        "getInstance() should return null before initialize() is called");
  }
}
