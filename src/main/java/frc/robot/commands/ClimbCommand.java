// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.ClimbConstants;
import frc.robot.constants.ClimbConstants.ClimbState;
import frc.robot.subsystems.ClimbSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ClimbCommand extends Command {

  private final ClimbSubsystem climbSubsystem;;
  private double wantedLeftPosition = 0;
  private double wantedRightPosition = 0;
  private double wantedLeftDuty = 0;
  private double wantedRightDuty = 0;

  /** Creates a new ClimbCommand. */
  public ClimbCommand() {
    this.climbSubsystem = ClimbSubsystem.getInstance();
    addRequirements(climbSubsystem);


  }

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addDoubleProperty("Wanted Left Duty", () -> wantedLeftDuty, (x) -> wantedLeftDuty = x);
    builder.addDoubleProperty("Wanted Right Duty", () -> wantedRightDuty, (x) -> wantedRightDuty = x);
    // builder.addDoubleProperty("Wanted Left Position", () -> wantedLeftPosition, (x) -> wantedLeftPosition = x);
    // builder.addDoubleProperty("Wanted Right Position", () -> wantedRightPosition, (x) -> wantedRightPosition = x);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    resetPulledMore();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    switch (climbSubsystem.getState()) {
      case IDLE:
      climbSubsystem.stop();
      break;

      case PREPARE_TO_CLIMB:
        climbSubsystem.setLeftPosition(ClimbConstants.OPEN_POSITION);
        climbSubsystem.setRightPosition(ClimbConstants.OPEN_POSITION);
        break;

      // case CLIMBING:
      //   climbSubsystem.climbAndBalance(ClimbConstants.TARGET_CLIMB_HEIGHT);
      //   if (climbSubsystem.isAtTarget(ClimbConstants.TARGET_CLIMB_HEIGHT) && climbSubsystem.isBalanced()) {
      //   }
      //   break;

      case CLIMBING:
        if(climbSubsystem.isLeftClosed() || climbSubsystem.isRightClosed()) {
          climbSubsystem.stop();
        } else {
          climbSubsystem.climbAndBalance();
        }
        break;

      case GET_OFF_CLIMB:
        climbSubsystem.setLeftPosition(ClimbConstants.OPEN_POSITION);
        climbSubsystem.setRightPosition(ClimbConstants.OPEN_POSITION);
      break;

      case CLOSED:
        climbSubsystem.setLeftPosition(ClimbConstants.CLOSED_POSITION);
        climbSubsystem.setRightPosition(ClimbConstants.CLOSED_POSITION);
      break;

      case TESTING:
        climbSubsystem.setLeftDuty(wantedLeftDuty);
        climbSubsystem.setRightDuty(wantedRightDuty);

        // climbSubsystem.setLeftPosition(wantedLeftPosition);
        // climbSubsystem.setRightPosition(wantedRightPosition);
      break;
      
      default:
        climbSubsystem.setState(ClimbState.IDLE);
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    climbSubsystem.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
