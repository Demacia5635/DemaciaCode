// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Gripper.subsystems.commands;


import edu.wpi.first.math.MathUtil;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.log.Log;
import frc.robot.Gripper.subsystems.subsystems.SubsystemGripper;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ControllerGripperCommand extends Command {
  private static final int MAX_TEST_POWER = 1;
    private final SubsystemGripper gripper;
    private final CommandController controller;
    private double voltageDiff1 = 0.0;
    private double voltageDiff2 = 0.0;
    /** Creates a new ControllerGripperCommand. */
    public ControllerGripperCommand(SubsystemGripper gripper, CommandController controller) {
      this.gripper = gripper;
      this.controller = controller;
      addRequirements(gripper);
      // Use addRequirements() here to declare subsystem dependencies.
    }
  
    // Called when the command is initially scheduled.
    @Override
    public void initialize() {
  
    }
    @Override
    public void initSendable(SendableBuilder builder) {
      super.initSendable(builder);
      builder.addDoubleProperty(
          "Voltage Diff 1",
          () -> voltageDiff1,
          // Clamps any input from Elastic so typos cannot exceed MAX_TEST_POWER
          (val) -> voltageDiff1 = MathUtil.clamp(val, -MAX_TEST_POWER, MAX_TEST_POWER));

    builder.addDoubleProperty(
        "Voltage Diff 2",
        () -> voltageDiff2,
        (val) -> voltageDiff2 = MathUtil.clamp(val, -MAX_TEST_POWER, MAX_TEST_POWER));
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // if(controller.leftBumper().getAsBoolean()){
    //   gripper.setClawPower(0.3);
    // }
    // else if(controller.rightBumper().getAsBoolean()){
    //   gripper.setClawPower(-0.3);
    // }
    // else{
    //   gripper.setClawPower(0);
    // }
    double p = controller.getRightY();
    double r = controller.getLeftX();
    double powerPitch = p * p * p* 0.05;
    double powerRoll = r * r * r * 0.05;
    if(gripper.isPitchAtHomeLimit()){
      gripper.setPowerWrist(0, powerRoll);
    }
    else if(gripper.isRollAtHomeLimit()){
      gripper.setPowerWrist(powerPitch, 0);
    }
    else if(gripper.isPitchAtHomeLimit() && gripper.isRollAtHomeLimit()){
      gripper.setPowerWrist(0, 0);
    }
    else {
    gripper.setPowerWrist(powerPitch,powerRoll);
    SmartDashboard.putNumber("Ultra Sonic", gripper.getBottleDistanceMeters());
    SmartDashboard.putNumber("power Pitch", powerPitch);
    SmartDashboard.putBoolean("Pitch Limit", gripper.isPitchAtHomeLimit());
    SmartDashboard.putBoolean("Roll Limit", gripper.isRollAtHomeLimit());
    SmartDashboard.putNumber("power Roll", powerRoll);
  
  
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
