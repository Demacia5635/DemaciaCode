// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.demacia.utils.chassis.Chassis;
import frc.demacia.utils.log.Log;
import frc.demacia.utils.motors.TalonFXMotor;
import frc.demacia.utils.sensors.LimitSwitch;
import frc.demacia.utils.sensors.Pigeon;
import frc.robot.commands.ClimbCalibrationCommand;
import frc.robot.constants.ClimbConstants;
import frc.robot.constants.ClimbConstants.ClimbState;

public class ClimbSubsystem extends SubsystemBase {
  /** Creates a new ClimbSubsystem. */

  private final TalonFXMotor leftMotor;
  private final TalonFXMotor rightMotor;
  private final LimitSwitch leftSwitch;
  private final LimitSwitch rightSwitch;
  private final Pigeon gyro;
  private boolean leftCalibrated;
  private boolean rightCalibrated;
  private boolean leftPulledMore;
  private boolean rightPulledMore;
  private ClimbState state = ClimbState.IDLE;
  public static ClimbSubsystem instance;

  public ClimbSubsystem() {
    leftMotor = new TalonFXMotor(ClimbConstants.LEFT_MOTOR_CONFIG);
    rightMotor = new TalonFXMotor(ClimbConstants.RIGHT_MOTOR_CONFIG);
    leftSwitch = new LimitSwitch(ClimbConstants.LEFT_SWITCH_CONFIG);
    rightSwitch = new LimitSwitch(ClimbConstants.RIGHT_SWITCH_CONFIG);
    gyro = Chassis.getInstance().getGyro();
    SmartDashboard.putData("Climb Subsystem", this);
    SmartDashboard.putData("Climb Calibration Command", new ClimbCalibrationCommand());
    SmartDashboard.putData("Climb Command", new ClimbCommand().onlyIf(climbSubsystem::isCalibrated));
    addSendableChooser();
    Log.putData("State", ()-> getState());
  }

  public static ClimbSubsystem getInstance() {
    if(instance == null) {
      instance = new ClimbSubsystem();
    }
    return instance;
  }

  public void stop() {
    leftMotor.stop();
    rightMotor.stop();
  }

  public void stopLeft() {
    leftMotor.stop();
  }

  public void stopRight() {
    rightMotor.stop();
  }

  public void resetCalibration() {
    leftCalibrated = false;
    rightCalibrated = false;
  }

  public boolean isRightClosed() {
    return rightSwitch.get();
  }

  public boolean isLeftClosed() {
    return leftSwitch.get();
  }

  public void setLeftCalibrated() {
    leftMotor.setEncoderPosition(0);
    leftCalibrated = true;
  }

  public void setRightCalibrated() {
    rightMotor.setEncoderPosition(0.0);
    rightCalibrated = true;
  }

  public boolean isLeftCalibrated() {
    return leftCalibrated;
  }

  public boolean isRightCalibrated() {
    return rightCalibrated;
  }

  public boolean isCalibrated() {
    return leftCalibrated && rightCalibrated;
  }

  public double getRightPosition() {
    return rightMotor.getCurrentPosition();
  }

  public double getLeftPosition() {
    return leftMotor.getCurrentPosition();
  }

  public void setRightDuty(double duty) {
    rightMotor.setDuty(duty);
  }

  public void setLeftDuty(double duty) {
    leftMotor.setDuty(duty);
  }

  public double getRoll() {
    return gyro.getCurrentRoll();
  }

  public void setLeftPosition(double position) {
    position = MathUtil.clamp(position, 0, ClimbConstants.OPEN_POSITION);
    leftMotor.setMotion(position);
  }

  public void setRightPosition(double position) {
    position = MathUtil.clamp(position, 0, ClimbConstants.OPEN_POSITION);
    rightMotor.setMotion(position);
  }

  public boolean isLeftAtTarget(double target) {
    return Math.abs(getLeftPosition() - target) <= ClimbConstants.POSITION_TOLERANCE;
  }

  public boolean isRightAtTarget(double target) {
    return Math.abs(getRightPosition() - target) <= ClimbConstants.POSITION_TOLERANCE;
  }

  // public void climbAndBalance(double target) {
  //   double roll = Math.toRadians(getRoll());
  //   double heightDiff = ClimbConstants.ARM_SEPERATION * Math.sin(roll);
  //   if(Math.abs(roll) > ClimbConstants.BALANCE_TOLERANCE) {
  //     double step = heightDiff / 2 * ClimbConstants.BALANCE_FACTOR;
  //     balanceOffset = MathUtil.clamp(balanceOffset + step, -ClimbConstants.MAX_BALANCE_CORRECTION, ClimbConstants.MAX_BALANCE_CORRECTION);
  //   }
  //     double leftTarget = target + balanceOffset;
  //     double rightTarget = target - balanceOffset;
  //     setPosition(leftTarget, rightTarget);   
  // }

  public void resetPulledMore(){
    leftPulledMore = false;
    rightPulledMore = false;
  }

  public void climbAndBalance(){
    double baseDuty = 1;
    double roll = getRoll();

    if(!leftPulledMore && !rightPulledMore && Math.abs(roll) > ClimbConstants.BALANCE_TOLERANCE){
      if(roll > 0){
        leftPulledMore = true;
      } else {
        rightPulledMore = true;
      }
    }

    leftDuty = baseDuty;
    rightDuty = baseDuty;

    double balanceAdjustment = MathUtil.clamp(roll * ClimbConstants.BALANCE_FACTOR, -ClimbConstants.MAX_BALANCE_CORRECTION, ClimbConstants.MAX_BALANCE_CORRECTION);

    if(leftPulledMore){
    rightDuty = baseDuty;
    leftDuty = MathUtil.clamp(baseDuty - Math.abs(balanceAdjustment), 0, 1);
    } else if(rightPulledMore){
    leftDuty = baseDuty;
    rightDuty = MathUtil.clamp(baseDuty - Math.abs(balanceAdjustment), 0, 1);
    }
    setLeftDuty(leftDuty);
    setRightDuty(rightDuty);
  }

  public boolean isBalanced() {
    double roll = Math.toRadians(getRoll());
    return Math.abs(roll) < ClimbConstants.BALANCE_TOLERANCE;
  }

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addDoubleProperty("Left Position", this::getLeftPosition, null);
    builder.addDoubleProperty("Right Position", this::getRightPosition, null);
    builder.addDoubleProperty("Roll", this::getRoll, null);
    builder.addBooleanProperty("Left Limit Switch", this::isLeftClosed, null);
    builder.addBooleanProperty("Right Limit Switch", this::isRightClosed, null);
    builder.addBooleanProperty("Is Calibrated", this::isCalibrated, null);
  }

  public void setState(ClimbState newState){
    state = newState;
  }

  public ClimbState getState(){
    return state;
  }

  public void addSendableChooser() {
    SendableChooser<ClimbState> stateChooser = new SendableChooser<>();

    for (ClimbState state : ClimbState.values()) {
      stateChooser.addOption(state.name(), state);
    }

    stateChooser.onChange(newState -> this.state = newState);
    SmartDashboard.putData("Climb State Chooser", stateChooser);
  }
}