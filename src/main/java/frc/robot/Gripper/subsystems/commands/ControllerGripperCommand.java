// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Gripper.subsystems.commands;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.log.Log;
import frc.robot.Gripper.subsystems.constants.ConstantsGripper;
import frc.robot.Gripper.subsystems.subsystems.SubsystemGripper;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ControllerGripperCommand extends Command {
      private  double clawPower = 0;
      private final SubsystemGripper gripper;
      private final CommandController controller;
      private double voltageDiff1And2 = 0.0;
      private double ksRoll = 0.26;
      private final double kg = (0.415 + 0.3) / 2;
      private final double ksPitch = (0.415 - 0.3) / 2;
      private double ksBottleRoll = 0.26;
      private double additionksKg = 0.05;
      private final double kgBottle = (0.75 + 0.58) / 2 + additionksKg;
      private final double ksBottlePitch = (0.75 - 0.58) / 2;
      private final double allowedError = Math.toRadians(10);
      // Stick gains: extra volts at full stick, on top of the kS/kG feedforward.
      private static final double PITCH_STICK_GAIN = 0.5;
      private static final double ROLL_STICK_GAIN = 0.001;

      private Timer openTimer;
    
      // private double voltageDiff2 = 0.0;
      /** Creates a new ControllerGripperCommand. */
      public ControllerGripperCommand(SubsystemGripper gripper, CommandController controller) {
        this.gripper = gripper;
        this.controller = controller;

        openTimer = new Timer();
        addRequirements(gripper);
        SmartDashboard.putData("controller command", this);
        // Use addRequirements() here to declare subsystem dependencies.
      }
    
      // Called when the command is initially scheduled.
      @Override
      public void initialize() {
    
      }
    
      @Override
      public void initSendable(SendableBuilder builder) {
        super.initSendable(builder);
        builder.addDoubleProperty("set Voltage Diff 1 & 2", () -> voltageDiff1And2, (x) -> voltageDiff1And2 = x);
        builder.addDoubleProperty("additionksRoll", () -> additionksKg, (x) -> additionksKg = x);
      }
    
      // Called every time the scheduler runs while the command is scheduled.
      @Override
      public void execute() {
        
        double p = -controller.getRightY();
        double r = controller.getLeftX();
        double voltPitch = p * p * p * PITCH_STICK_GAIN;
        double voltRoll = r * r * r * ROLL_STICK_GAIN;
        double finalVoltageRoll = voltRoll +
          ((gripper.getIsBottleSecured()) ? 
            Math.signum(voltRoll) * ksBottleRoll : 
            Math.signum(voltRoll) * ksRoll);
        double finalVoltagePitch = voltPitch +
          ((gripper.getIsBottleSecured()) ? 
            Math.signum(voltPitch) * ksBottlePitch + kgBottle * Math.cos(gripper.getPitch()) :
            Math.signum(voltPitch) * ksPitch + kg * Math.cos(gripper.getPitch()))
          ;
    
        if (gripper.getRoll() < ConstantsGripper.MIN_ROLL + allowedError
            || gripper.getRoll() > ConstantsGripper.MAX_ROLL - allowedError
            || gripper.getPitch() < ConstantsGripper.MIN_PITCH + allowedError
            || gripper.getPitch() > ConstantsGripper.MAX_PITCH - allowedError) {
          if (gripper.getRoll() < ConstantsGripper.MIN_ROLL + allowedError) {
            Log.log("0.1");
            gripper.moveWristVoltage(finalVoltagePitch, Math.min(0, finalVoltageRoll));
          } else if (gripper.getRoll() > ConstantsGripper.MAX_ROLL - allowedError) {
            Log.log("0.2");
            gripper.moveWristVoltage(finalVoltagePitch, Math.max(0, finalVoltageRoll));
          }
         if (gripper.getPitch() < ConstantsGripper.MIN_PITCH + allowedError) {
    Log.log("0.3");
    gripper.moveWristVoltage(
        Math.max(0, finalVoltagePitch),
        finalVoltageRoll
);
    } else if (gripper.getPitch() > ConstantsGripper.MAX_PITCH - allowedError) {
    Log.log("0.4");
    gripper.moveWristVoltage(
        Math.min(0, finalVoltagePitch),
        finalVoltageRoll
    );
}
        } else {
          Log.log(finalVoltagePitch + "finalVoltagePitch");
          Log.log(finalVoltageRoll + "finalVoltageRoll");
          gripper.moveWristVoltage(finalVoltagePitch, finalVoltageRoll);
    
        }

        if (openTimer.isRunning() && !openTimer.hasElapsed(0.3)) {
          openClaw();
          gripper.setClawPower(clawPower);
        } else if(controller.getRightTrigger() > 0.1 && !openTimer.isRunning()){
          openTimer.stop();
          openTimer.restart();
          gripper.releaseStuckClaw();
        } else if(controller.getLeftTrigger() > 0.1){
          closeClaw();
          gripper.setClawPower(clawPower);
        } else{
          gripper.setClawPower(0);
        }

        if (gripper.isClawStuck()) {
          gripper.setIsBottleSecured(true);
        }

        if (openTimer.hasElapsed(0.3)) {
          openTimer.stop();
          openTimer.reset();
          gripper.setClawPower(0);
          gripper.setIsBottleSecured(false);
        }

        // gripper.setClawPower(((controller.getLeftTrigger() - controller.getRightTrigger())*0.5));
                

        
    
    
    // gripper.moveWristVoltage(finalVoltagePitch, finalVoltageRoll);
  // gripper.setVoltageDiff1(-vol tageDiff1And2);
  // gripper.setVoltageDiff2(voltageDiff1And2);

  }

  public void 
  openClaw(){
    this.clawPower = -ConstantsGripper.GRIPPER_POWER;
  }
  public void closeClaw(){
    this.clawPower = ConstantsGripper.GRIPPER_POWER;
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
