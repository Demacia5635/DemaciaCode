package frc.demacia.kinematics;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

import static org.junit.jupiter.api.Assertions.*;

public class AccelerationLimitTest {
    private DemaciaKinematics kinematics;
    private Method accelerationLimitMethod;

    private static final Translation2d[] MODULE_POSITIONS = {
        new Translation2d(-0.3, 0.3),
        new Translation2d(0.3, 0.3),
        new Translation2d(-0.3, -0.3),
        new Translation2d(0.3, -0.3)
    };

    private static final double MAX_LINEAR_DELTA = 0.2;
    private static final double MAX_RADIAL_DELTA = 0.4;

    @BeforeEach
    public void setUp() {
        kinematics = new DemaciaKinematics(MODULE_POSITIONS);
        try {
            accelerationLimitMethod = DemaciaKinematics.class.getDeclaredMethod("accelerationLimit", ChassisSpeeds.class);
            accelerationLimitMethod.setAccessible(true);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
        try {
            Field lastSpeedsField = DemaciaKinematics.class.getDeclaredField("lastSpeeds");
            lastSpeedsField.setAccessible(true);
            lastSpeedsField.set(kinematics, new ChassisSpeeds());
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
    }

    private void setLastSpeeds(ChassisSpeeds speeds) {
        try {
            Field lastSpeedsField = DemaciaKinematics.class.getDeclaredField("lastSpeeds");
            lastSpeedsField.setAccessible(true);
            lastSpeedsField.set(kinematics, speeds);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
    }

    private ChassisSpeeds callAccelerationLimit(ChassisSpeeds speeds) {
        try {
            accelerationLimitMethod.invoke(kinematics, speeds);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
        return speeds;
    }

    private ChassisSpeeds getLastSpeeds() {
        try {
            Field lastSpeedsField = DemaciaKinematics.class.getDeclaredField("lastSpeeds");
            lastSpeedsField.setAccessible(true);
            return (ChassisSpeeds) lastSpeedsField.get(kinematics);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
    }

    @Test
    public void accelerationLimit_noChangeWhenWithinLimits() {
        ChassisSpeeds speeds = new ChassisSpeeds(0.1, 0.1, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.1, result.vxMetersPerSecond, 0.001);
        assertEquals(0.1, result.vyMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.1, last.vxMetersPerSecond, 0.001);
        assertEquals(0.1, last.vyMetersPerSecond, 0.001);
        assertEquals(0.0, last.omegaRadiansPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_linearClamp() {
        ChassisSpeeds speeds = new ChassisSpeeds(1.0, 0.0, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.2, result.vxMetersPerSecond, 0.001);
        assertEquals(0.0, result.vyMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.2, last.vxMetersPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_radialClamp() {
        ChassisSpeeds speeds = new ChassisSpeeds(0.0, 1.0, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.4, result.vyMetersPerSecond, 0.001);
        assertEquals(0.0, result.vxMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.4, last.vyMetersPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_rotationFromLastDirection() {
        setLastSpeeds(new ChassisSpeeds(1.0, 0.0, 0.0));
        ChassisSpeeds speeds = new ChassisSpeeds(0.0, 1.0, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.8, result.vxMetersPerSecond, 0.001);
        assertEquals(0.4, result.vyMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.8, last.vxMetersPerSecond, 0.001);
        assertEquals(0.4, last.vyMetersPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_lastSpeedsZero() {
        ChassisSpeeds speeds = new ChassisSpeeds(0.5, 0.3, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.2, result.vxMetersPerSecond, 0.001);
        assertEquals(0.3, result.vyMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.2, last.vxMetersPerSecond, 0.001);
        assertEquals(0.3, last.vyMetersPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_speedsMutatedInPlace() {
        ChassisSpeeds speeds = new ChassisSpeeds(2.0, 3.0, 1.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.2, result.vxMetersPerSecond, 0.001);
        assertEquals(0.4, result.vyMetersPerSecond, 0.001);
        assertEquals(1.0, result.omegaRadiansPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_lastSpeedsUpdated() {
        ChassisSpeeds speeds = new ChassisSpeeds(0.3, 0.5, 2.0);
        callAccelerationLimit(speeds);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.3, last.vxMetersPerSecond, 0.001);
        assertEquals(0.5, last.vyMetersPerSecond, 0.001);
        assertEquals(2.0, last.omegaRadiansPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_linearDecel() {
        setLastSpeeds(new ChassisSpeeds(1.0, 0.0, 0.0));
        ChassisSpeeds speeds = new ChassisSpeeds(0.5, 0.0, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.8, result.vxMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.8, last.vxMetersPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_radialDecel() {
        setLastSpeeds(new ChassisSpeeds(0.0, 1.0, 0.0));
        ChassisSpeeds speeds = new ChassisSpeeds(0.0, 0.5, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.6, result.vyMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.6, last.vyMetersPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_omegaUnchanged() {
        ChassisSpeeds speeds = new ChassisSpeeds(0.3, 0.5, 3.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(3.0, result.omegaRadiansPerSecond, 0.001);
    }

    @Test
    public void accelerationLimit_bothAxesClamped() {
        ChassisSpeeds speeds = new ChassisSpeeds(5.0, 5.0, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.2, result.vxMetersPerSecond, 0.001);
        assertEquals(0.4, result.vyMetersPerSecond, 0.001);
    }

    @Test
    public void acceleration_limit_smallChangeUnderThreshold() {
        ChassisSpeeds speeds = new ChassisSpeeds(0.01, 0.02, 0.0);
        ChassisSpeeds result = callAccelerationLimit(speeds);
        assertEquals(0.01, result.vxMetersPerSecond, 0.001);
        assertEquals(0.02, result.vyMetersPerSecond, 0.001);
        ChassisSpeeds last = getLastSpeeds();
        assertEquals(0.01, last.vxMetersPerSecond, 0.001);
        assertEquals(0.02, last.vyMetersPerSecond, 0.001);
    }
}
