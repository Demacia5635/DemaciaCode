package frc.robot;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.controller.CommandController.ControllerType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.demacia.utils.chassis.DriveCommand;
import frc.robot.Gripper.subsystems.commands.ControllerGripperCommand;
import frc.robot.Gripper.subsystems.subsystems.SubsystemGripper;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
* the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer implements Sendable {

  public static CommandController controller = new CommandController(0, ControllerType.kXbox);
  public static DriveCommand driveCommand;
  private final SubsystemGripper gripperSubsystem;
  private final ControllerGripperCommand gripperCommand;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    SmartDashboard.putData("RC", this);
    // Chassis.initialize(RobotCChassisConstants.CHASSIS_CONFIG);
    // driveCommand = new DriveCommand(Chassis.getInstance(), controller);

    gripperSubsystem = new SubsystemGripper();
    gripperCommand = new ControllerGripperCommand(gripperSubsystem, controller);
    gripperSubsystem.setDefaultCommand(gripperCommand);

    controller.leftBumper().onTrue(new InstantCommand(()->gripperCommand.closeClaw()));
    controller.rightBumper().onTrue(new InstantCommand(()->gripperCommand.openClaw()));
    // RobotPose.initialize(
    //   RobotCChassisConstants.STATE_STD, 
    //   RobotCChassisConstants.VisionConstants.visionConfig);

    configureBindings();
    setDefaultCommands();
    setController();
  }

  private void configureBindings() {

  }

  private void setDefaultCommands() {
    // Chassis.getInstance().setDefaultCommand(driveCommand);
  }

  private void setController() {
    
  }

  @Override
  public void initSendable(SendableBuilder builder) {
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return null;
  }
}