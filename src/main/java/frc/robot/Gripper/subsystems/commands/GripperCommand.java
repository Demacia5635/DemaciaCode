// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Gripper.subsystems.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.log.Log;
import frc.robot.Gripper.subsystems.constants.ConstantsGripper;
import frc.robot.Gripper.subsystems.subsystems.SubsystemGripper;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class GripperCommand extends Command {
  private final double OPEN_TIME = 0.3;
  private final double KPPitch = 3;
  private final double KPRoll = 0.005;
  private final double MAX_PITCH = 0.5;
  private final double MAX_ROLL = 0.001;
  private final SubsystemGripper gripper;
  private final CommandController controller;

  record gains(double ksRoll, double kg, double ksPitch) {}
  gains bottleGains = new gains(0.26, (0.75 + 0.58) / 2 + 0.05, (0.75 - 0.58) / 2);
  gains normalGains = new gains(0.26, (0.415 + 0.3) / 2, (0.415 - 0.3) / 2);
  private final double allowedError = Math.toRadians(10);

  private Timer openTimer;

  // private double voltageDiff2 = 0.0;
  /** Creates a new ControllerGripperCommand. */
  public GripperCommand(SubsystemGripper gripper, CommandController controller) {
    this.gripper = gripper;
    this.controller = controller;

    openTimer = new Timer();
    addRequirements(gripper);
    SmartDashboard.putData("controller command", this);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {

  }

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    // get the p/r values from the controller and cube them to make it easier to control at low speeds
    double p = -controller.getRightY();
    double r = controller.getLeftX();
    double voltPitch = p * p * p * MAX_PITCH;
    double voltRoll = r * r * r * MAX_ROLL;

    boolean isBottleSecured = gripper.getIsBottleSecured();
    gains currentGains = isBottleSecured ? bottleGains : normalGains;

    // go to 0/0 if the controller is pressed and bottle is secured
    if ((isBottleSecured && controller.getLeftTrigger() > 0.1)) {
      p = MathUtil.clamp(-gripper.getPitch() * KPPitch, -MAX_PITCH, MAX_PITCH);
      r = MathUtil.clamp(-gripper.getRoll() * KPRoll, -MAX_ROLL, MAX_ROLL);
    }

    // add the gravity compensation and static friction compensation to the voltage 
    double finalVoltageRoll = voltRoll + Math.signum(r)*currentGains.ksRoll;
    double finalVoltagePitch = voltPitch + Math.signum(p)*currentGains.ksPitch + currentGains.kg * Math.cos(gripper.getPitch());

    // limit the voltage to 0 if the gripper is at its limits
    if (gripper.getRoll() < ConstantsGripper.MIN_ROLL + allowedError && finalVoltageRoll < 0) {
      Log.log("Roll is at min limit");
      finalVoltageRoll = 0;
    } else if (gripper.getRoll() > ConstantsGripper.MAX_ROLL - allowedError && finalVoltageRoll > 0) {
      Log.log("Roll is at max limit");
      finalVoltagePitch = 0;
    }
    if (gripper.getPitch() < ConstantsGripper.MIN_PITCH + allowedError && finalVoltagePitch < 0) {
      Log.log("Pitch is at min limit");
      finalVoltageRoll = 0;
    } else if (gripper.getPitch() > ConstantsGripper.MAX_PITCH - allowedError && finalVoltagePitch > 0) {
      Log.log("Pitch is at max limit");
      finalVoltageRoll = 0;
    }

    // set the voltage to the motors
    Log.log(finalVoltagePitch + "finalVoltagePitch");
    Log.log(finalVoltageRoll + "finalVoltageRoll");
    gripper.moveWristVoltage(finalVoltagePitch, finalVoltageRoll);

    // handle the claw opening and closing with the triggers, and if the claw is stuck, set the bottle secured to true
    if (openTimer.isRunning()) { // in the process of opening the claw
      if (openTimer.hasElapsed(OPEN_TIME)) { // claw has been opened - stop the motor and reset the timer
        openTimer.stop();
        openTimer.reset();
        gripper.setClawPower(0);
        gripper.setIsBottleSecured(false);
      } else { // claw not opened yet - keep running the motor to open the claw
        gripper.setClawPower(-ConstantsGripper.GRIPPER_POWER);
      }
    } else if (controller.getRightTrigger() > 0.1) { // start the process of opening the claw
      openTimer.restart();
      gripper.releaseStuckClaw();
      gripper.setClawPower(-ConstantsGripper.GRIPPER_POWER);
    } else if (controller.getLeftTrigger() > 0.1) { // close the claw
      if (gripper.isClawStuck()) { // already secured the bottle, stop the motor and set the bottle secured to true
        gripper.setIsBottleSecured(true);
        gripper.setClawPower(0);
      } else { // not secured the bottle yet, keep running the motor to close the claw
        gripper.setClawPower(ConstantsGripper.GRIPPER_POWER);
      }
    } else { // stop the claw motor if no triggers are pressed
      gripper.setClawPower(0);
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    gripper.stopWristMotors();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
