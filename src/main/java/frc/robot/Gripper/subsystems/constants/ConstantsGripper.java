package frc.robot.Gripper.subsystems.constants;

import frc.demacia.utils.motors.BaseMotorConfig.Canbus;
import frc.demacia.utils.motors.TalonFXConfig;
import frc.demacia.utils.motors.TalonSRXConfig;
import frc.demacia.utils.sensors.LimitSwitchConfig;
import frc.demacia.utils.sensors.UltraSonicSensorConfig;

public class ConstantsGripper {

    // --------------------------------------------------------- Calibration ------------------------------------------------------------
    public static double ZeroPositionCalibrate = 0;
    public static final double MIN_PITCH  = Math.toRadians(-90); // -90 degrees
    public static final double MAX_PITCH = Math.toRadians(  90); // 90 degrees
    public static final double MIN_ROLL = Math.toRadians(-170); // -90 degrees
    public static final double MAX_ROLL = Math.toRadians(170); // 90 degrees

    // --------------------------------------------------------- Limit Switches ---------------------------------------------------------
    public static final int ROLL_LIMIT_SWITCH_ID = 9;
    public static final String ROLL_LIMIT_SWITCH_NAME = "Roll_Limit";
    public static final boolean ROLL_LIMIT_SWITCH_INVERTED = true;
    public static final LimitSwitchConfig ROLL_LIMIT_SWITCH_CONFIG = new LimitSwitchConfig(
        ROLL_LIMIT_SWITCH_NAME, ROLL_LIMIT_SWITCH_ID
    ).withInvert(ROLL_LIMIT_SWITCH_INVERTED);

    public static final int PITCH_LIMIT_SWITCH_ID = 6;
    public static final String PITCH_LIMIT_SWITCH_NAME = "Pitch_Limit";
    public static final boolean PITCH_LIMIT_SWITCH_INVERTED = true;
    public static final LimitSwitchConfig PITCH_LIMIT_SWITCH_CONFIG = new LimitSwitchConfig(
        PITCH_LIMIT_SWITCH_NAME, PITCH_LIMIT_SWITCH_ID
    ).withInvert(PITCH_LIMIT_SWITCH_INVERTED);

    // --------------------------------------------------- Shared Kraken Defaults -------------------------------------------------------
    public static final Canbus MOTORS_CANBUS = Canbus.Rio;

    private static final boolean IS_BRAKE = true;
    private static final boolean IS_INVERTED = true;
    private static final double GEAR_RATIO = 3; 
    private static final double MAX_CURRENT = 35;
    // Stall detection, identical for both differential motors. A finite stuck
    // duration so a tripped motor re-enables itself instead of staying off
    // until reboot (nothing calls releaseStuck() on the wrist motors).
    private static final double STALL_CURRENT = 30;
    private static final double STALL_VELOCITY = 0.1;
    private static final double STALL_CONFIRM_SECONDS = 0.1;
    private static final double STUCK_DURATION_SECONDS = 1.0;
    // --------------------------------------------------- Kraken Roll (TalonFX) --------------------------------------------------------
    public static final double DIFFERENTIAL_KP = 0;
    public static final double DIFFERENTIAL_KI = 0;
    public static final double DIFFERENTIAL_KD = 0;
    public static final double DIFFERENTIAL_KS = 0;
    public static final double DIFFERENTIAL_KV = 0;
    public static final double DIFFERENTIAL_KA = 0;
    public static final double DIFFERENTIAL_KG = 0;

    public static final int DIFFERENTIAL2_ID = 11;
    public static final String DIFFERENTIAL1_NAME = "Differential1";
    public static final int DIFFERENTIAL1_ID = 19;
    public static final String DIFFERENTIAL2_NAME = "Differential2";
    
    public static final TalonFXConfig DIFFERENTIAL1_CONFIG = new TalonFXConfig(DIFFERENTIAL1_NAME, DIFFERENTIAL1_ID, MOTORS_CANBUS)
        .withBrake(IS_BRAKE)
        .withInvert(!IS_INVERTED)
        .withRadiansMotor(GEAR_RATIO)
        .withCurrent(MAX_CURRENT)
        .withDetectStall(STALL_CURRENT, STALL_VELOCITY, STALL_CONFIRM_SECONDS, STUCK_DURATION_SECONDS);

    public static final TalonFXConfig DIFFERENTIAL2_CONFIG = new TalonFXConfig(DIFFERENTIAL2_NAME, DIFFERENTIAL2_ID, MOTORS_CANBUS)
        .withBrake(IS_BRAKE)
        .withInvert(IS_INVERTED) // Opposite inversion for the second motor
        .withRadiansMotor(GEAR_RATIO)
        .withDetectStall(STALL_CURRENT, STALL_VELOCITY, STALL_CONFIRM_SECONDS, STUCK_DURATION_SECONDS)
        .withCurrent(MAX_CURRENT);
 
    // ------------------------------------------------- Snowblower Claw (TalonSRX) -----------------------------------------------------
    public static final int SNOWBLOWER_CLAW_ID = 61;
    public static final String SNOWBLOWER_CLAW_NAME = "Snowblower_Claw";
    public static final double DISTANCE_TO_BOTTLE = 0.05;
    public static final double GRIPPER_POWER=0.9;
    
    public static final double DISTANCE_TO_BOTTLE_CLAMP = 0.1;
    public static final TalonSRXConfig SNOWBLOWER_CLAW_CONFIG = new TalonSRXConfig(SNOWBLOWER_CLAW_NAME, SNOWBLOWER_CLAW_ID)
        .withCurrent(7)
        .withDetectStall(5, 0.2, 0.03);

    // ------------------------------------------------------- Ultrasonic Sensor --------------------------------------------------------
    public static final UltraSonicSensorConfig ULTRASONIC_SENSOR_CONFIG = new UltraSonicSensorConfig(
       "Ultra Sonic_Sensor", 1, 0);

    // ------------------------------------------------------- States & Poses -----------------------------------------------------------
    public static enum GripperState {
        IDLE(0,0),
        POSE1(ConstantsGripper.POSE1_PITCH_RADIANS, ConstantsGripper.POSE1_ROLL_RADIANS),
        POSE2(ConstantsGripper.POSE2_PITCH_RADIANS, ConstantsGripper.POSE2_ROLL_RADIANS),
        SECURING(0,0),
        MANUAL(0,0);

     public double targetPitchRadians;
     public double targetRollRadians;
         GripperState(double targetPitchRadians, double targetRollRadians) {
            this.targetPitchRadians = targetPitchRadians;
            this.targetRollRadians = targetRollRadians;
        }
        
    }

    public enum CalibrateSide {
        NONE,
        PITCH,
        ROLL
    }

    // Pose 1: Pitch 45°, Roll 90°
    public static final double POSE1_PITCH_RADIANS = Math.toRadians(45.0);
    public static final double POSE1_ROLL_RADIANS = Math.toRadians(90.0);

    // Pose 2: Pitch 0°, Roll 0°
    public static final double POSE2_PITCH_RADIANS = Math.toRadians(0.0);
    public static final double POSE2_ROLL_RADIANS = Math.toRadians(0.0);
    public static final double POWER_CLAW = 0.6;
}
