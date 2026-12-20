package frc.robot.Gripper.subsystems.subsystems;

import static frc.robot.Gripper.subsystems.constants.ConstantsGripper.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.demacia.utils.log.Log;
import frc.demacia.utils.motors.TalonFXMotor;
import frc.demacia.utils.motors.TalonSRXMotor;
import frc.demacia.utils.sensors.LimitSwitch;
import frc.demacia.utils.sensors.UltraSonicSensor;
import frc.robot.Gripper.subsystems.constants.ConstantsGripper.CalibrateSide;
import frc.robot.Gripper.subsystems.constants.ConstantsGripper.GripperState;

public class SubsystemGripper extends SubsystemBase {

  // =========================================================================
  // Enums & State
  // =========================================================================


  private GripperState state = GripperState.IDLE;
  private CalibrateSide calibrateSide = CalibrateSide.NONE;

  // --- Snowblower Claw (TalonSRX) ---
  public TalonSRXMotor snowblowerClawMotor;
  private boolean isBottleSecured = false;

  // --- Ultrasonic Sensor ---
  public UltraSonicSensor ultraSonicSensor;

  // --- Kraken Motors (TalonFX) ---
  private final TalonFXMotor differntial1;
  private final TalonFXMotor differential2;

  // --- Limit Switches ---
  private final LimitSwitch pitchLimit;
  private final LimitSwitch rollLimit;

  // =========================================================================
  // Constructor & Telemetry
  // =========================================================================

  public SubsystemGripper() {
    // Snowblower Claw Init
    snowblowerClawMotor = new TalonSRXMotor(SNOWBLOWER_CLAW_CONFIG);
   

    // Ultrasonic Sensor Init
    // ultraSonicSensor = new UltraSonicSensor(ULTRASONIC_SENSOR_CONFIG);

    // Kraken Motors Init
    differntial1 = new TalonFXMotor(DIFFERENTIAL1_CONFIG);
    differential2 = new TalonFXMotor(DIFFERENTIAL2_CONFIG);

    // Limit Switches Init
    pitchLimit = new LimitSwitch(PITCH_LIMIT_SWITCH_CONFIG);
    rollLimit = new LimitSwitch(ROLL_LIMIT_SWITCH_CONFIG);
    addSendableChooser();

    // Publish Subsystem & Elastic Choosers
    SmartDashboard.putData("Gripper Subsystem", this);
    SmartDashboard.putData("resetToAbsoluteZero", new InstantCommand(() -> atCalibrationPoint()).ignoringDisable(true));
    addCalibrateChooser();

  }

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    // builder.addDoubleProperty("UltraSonicDistance", this::getBottleDistanceMeters, null);
    // builder.addDoubleProperty("Current", this::getClawMotorCurrent, null);
    builder.addStringProperty("Current State", () -> state.name(), null);
    builder.addStringProperty("Calibrate Side", () -> calibrateSide.name(), null);
    builder.addBooleanProperty("Pitch Limit Switch", this::isPitchAtHomeLimit, null);
    builder.addBooleanProperty("Roll Limit Switch", this::isRollAtHomeLimit, null);
    builder.addDoubleProperty("Pitch Position", this::getPitch, null);
    builder.addDoubleProperty("Roll Position", this::getRoll, null);
    builder.addBooleanProperty("isBottleSecured", this::getIsBottleSecured, this::setIsBottleSecured);

    
    
    builder.addDoubleProperty("veldif", 
      () -> Math.round(Math.abs(
        Math.abs(differntial1.getCurrentVelocity()) - Math.abs(differential2.getCurrentVelocity())
        ) * 10.0), 
      null);
  }

  public boolean getIsBottleSecured() {
    return isBottleSecured;
  }

  public void setIsBottleSecured(boolean isBottleSecured) {
    this.isBottleSecured = isBottleSecured;
  }

  public boolean isClawStuck() {
    return snowblowerClawMotor.isStuck();
  }

  public void releaseStuckClaw() {
    snowblowerClawMotor.releaseStuck();
  }

  // =========================================================================
  // State & Calibration Choosers (Elastic)
  // =========================================================================

  public void setState(GripperState newState) {
    state = newState;
    Log.log("Gripper state changed to: " + state);
  }

  public GripperState getState() {
    return state;
  }
  /**
   * Inverse of the mix used by moveWristVoltage / setWristPosition
   * (d1 = pitch + roll, d2 = pitch - roll), so roll = (d1 - d2) / 2 and a
   * positive roll command increases getRoll().
   */
  public double getRoll(){
    return (differntial1.getCurrentPosition() - differential2.getCurrentPosition()) / 2;
  }
  public double getPitch(){
    return (differential2.getCurrentPosition() + differntial1.getCurrentPosition()) / 2;
  }

  public CalibrateSide getCalibrateSide() {
    return calibrateSide;
  }
  public void setVoltageDiff1(double voltage){
    differntial1.setVoltage(voltage);
    
  }
  public void setVoltageDiff2(double voltage){
    differential2.setVoltage(voltage);
  }
  

  public void setCalibrateSide(CalibrateSide side) {
    calibrateSide = side;
    Log.log("Calibrate side changed to: " + calibrateSide);
  }

  public void addSendableChooser() {
    SendableChooser<GripperState> stateChooser = new SendableChooser<>();
    stateChooser.setDefaultOption(GripperState.IDLE.name(), GripperState.IDLE);
    for (GripperState s : GripperState.values()) {
      stateChooser.addOption(s.name(), s);
    }
    stateChooser.onChange(this::setState);
    SmartDashboard.putData("Gripper State Chooser", stateChooser);
  }

  public void addCalibrateChooser() {
    SendableChooser<CalibrateSide> calibrateChooser = new SendableChooser<>();
    calibrateChooser.setDefaultOption(CalibrateSide.NONE.name(), CalibrateSide.NONE);
    for (CalibrateSide side : CalibrateSide.values()) {
      calibrateChooser.addOption(side.name(), side);
    }
    calibrateChooser.onChange(this::setCalibrateSide);
    SmartDashboard.putData("Calibrate Side Chooser", calibrateChooser);
  }

  // =========================================================================
  // Snowblower Claw Control
  // =========================================================================

  public void setClawPower(double power) {
    snowblowerClawMotor.setDuty(power);
  }

  public void stopClaw() {
    snowblowerClawMotor.stop();
  }

  // public double getClawMotorCurrent() {
  //   return snowblowerClawMotor.getCurrentCurrent();
  // }


  //  public boolean SecuringClaw() {
  // //  double distance = getBottleDistanceMeters();
  //   if (DISTANCE_TO_BOTTLE < distance && DISTANCE_TO_BOTTLE_CLAMP > distance && !isBottleSecured) {
  //         return true;
  //  } else if(DISTANCE_TO_BOTTLE > distance && DISTANCE_TO_BOTTLE_CLAMP > distance && !isBottleSecured) {
  //         return false;
  //       }
  //       return false;
  //     }

  // =========================================================================
  // Sensors & Limit Switches
  // =========================================================================

  // public double getBottleDistanceMeters() {
  //   return ultraSonicSensor.get();
  // }

  public boolean isPitchAtHomeLimit() {
    return pitchLimit.get();
  }

  public boolean isRollAtHomeLimit() {
    return rollLimit.get();
  }

  public boolean isWristAtHomeLimit() {
    return isPitchAtHomeLimit() && isRollAtHomeLimit();
  }

  // =========================================================================
  // Kraken Wrist Control & Calibration
  // =========================================================================

  public void setWristPosition(double targetPitch, double targetRoll) {
    targetPitch = MathUtil.clamp(targetPitch, MIN_PITCH, MAX_PITCH);
    targetRoll = MathUtil.clamp(targetRoll, MIN_ROLL, MAX_ROLL);
    differntial1.setPositionVoltage(targetPitch + targetRoll);
    differential2.setPositionVoltage(targetPitch - targetRoll);
  }
  public void setPowerWrist(double powerPitch, double powerRoll) {
    //differntial1.setDuty(powerPitch + powerRoll);
    //differential2.setDuty(powerPitch - powerRoll);
  }

  public void moveWristVoltage(double voltsPitch, double voltsRoll) {
    // Symmetric differential mix: equal and opposite roll on each motor,
    // so a pure roll command adds no pitch component.
    differntial1.setVoltage(voltsPitch + voltsRoll);
    differential2.setVoltage(voltsPitch - voltsRoll);
  }

  public void stopWristMotors() {
    differntial1.stop();
    differential2.stop();
  }

  public void Rightcalibrate() {
    if (isPitchAtHomeLimit()) {
      differntial1.setEncoderPosition(0);
      differential2.setEncoderPosition(0);
      ZeroPositionCalibrate = 0;
    }
  }

  public void Leftcalibrate() {
    if (isPitchAtHomeLimit()) {
      differntial1.setEncoderPosition(0);
      differential2.setEncoderPosition(0);
      ZeroPositionCalibrate = 0;
    }
  }

  public void atCalibrationPoint() {
    differntial1.setEncoderPosition(0);
    differential2.setEncoderPosition(0);
  }

  // =========================================================================
  // Periodic Loop
  // =========================================================================

  @Override
  public void periodic() {}
}
