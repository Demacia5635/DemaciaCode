package frc.robot;

import java.util.List;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import frc.demacia.path.DemaciaTrajectory;
import frc.demacia.path.commands.FollowTrajectoryCommand;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.controller.CommandController.ControllerType;
import edu.wpi.first.wpilibj2.command.Command;
import frc.demacia.RobotPose.RobotPose;
import frc.demacia.utils.chassis.Chassis;
import frc.demacia.utils.chassis.DriveCommand;
import frc.robot.chassis.RobotCChassisConstants;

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

  public static CommandController controller = new CommandController(0, ControllerType.kPS5);

  public static DriveCommand driveCommand;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  private final SendableChooser<Command> autonomous = new SendableChooser<>();
  public static final List<Pose2d> SAMPLE_PATH = List.of(
      Pose2d.kZero,
      new Pose2d(2, -2, Rotation2d.fromDegrees(90)),
      new Pose2d(2, 0, Rotation2d.fromDegrees(180)),
      new Pose2d(1.5, -1, Rotation2d.fromDegrees(270)),
      Pose2d.kZero);

  public RobotContainer() {
    SmartDashboard.putData("RC", this);
    Chassis.initialize(RobotCChassisConstants.CHASSIS_CONFIG);
    driveCommand = new DriveCommand(Chassis.getInstance(), controller);

    RobotPose.initialize(
      RobotCChassisConstants.STATE_STD, 
      RobotCChassisConstants.VisionConstants.visionConfig);

    Chassis chassis = Chassis.getInstance();
    autonomous.setDefaultOption("Do nothing", chassis.run(chassis::stop));
    autonomous.addOption("Straight 1 m", followPath(List.of(Pose2d.kZero, new Pose2d(1, 0, Rotation2d.kZero))));
    autonomous.addOption("Sample loop", followPath(SAMPLE_PATH));
    SmartDashboard.putData("Autonomous", autonomous);
    configureBindings();
    setDefaultCommands();
    setController();
  }

  private void configureBindings() {

  }

  private void setDefaultCommands() {
    Chassis.getInstance().setDefaultCommand(driveCommand);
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
    return autonomous.getSelected();
  }

  private Command followPath(List<Pose2d> points) {
    Chassis chassis = Chassis.getInstance();
    return new FollowTrajectoryCommand(new DemaciaTrajectory(points))
        .andThen(chassis.run(chassis::stop));
  }
}