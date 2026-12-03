package frc.robot;

import java.security.PublicKey;
import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.controller.CommandController.ControllerType;
import frc.demacia.vision.utils.Vision;
import frc.demacia.wpilibSwerve.command.SwerveCommand;
import edu.wpi.first.wpilibj2.command.Command;
import frc.demacia.RobotPose.RobotPose;
import frc.demacia.path.DemaciaTrajectory;
import frc.demacia.path.commands.FollowTrajectoryCommand;
import frc.demacia.utils.chassis.Chassis;
import frc.demacia.utils.chassis.DriveCommand;
import frc.robot.chassis.MK4iChassisConstants;
import frc.robot.chassis.MK5nChassisConstansRobotC;
import frc.robot.chassis.RobotCChassisConstants;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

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
  public static FollowTrajectoryCommand pathCommand;
  public List<Pose2d> points = new ArrayList<Pose2d>();
  public DemaciaTrajectory trajectory;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    SmartDashboard.putData("RC", this);
    Chassis.initialize(MK5nChassisConstansRobotC.CHASSIS_CONFIG);
    // driveCommand = new SwerveCommand(controller, new Vision((VisionConstants.Tags.TAGS_ARRAY)));
    driveCommand = new DriveCommand(controller);
    addPoints();

    RobotPose.initialize(
      RobotCChassisConstants.STATE_STD, 
      RobotCChassisConstants.VisionConstants.visionConfig);

    configureBindings();
    setDefaultCommands();
    setController();
  }

  private void configureBindings() {

  }

  private void setDefaultCommands() {
    Chassis.getInstance().setDefaultCommand(driveCommand);
    // controller.leftButton().onTrue(new FollowTrajectoryCommand(new DemaciaTrajectory(points), driveCommand));
  }

  private void setController() {
    
  }

  @Override
  public void initSendable(SendableBuilder builder) {

  }

  public void addPoints(){
    points.add(new Pose2d(new Translation2d(0, 0), new Rotation2d(0)));
    points.add(new Pose2d(new Translation2d(2, -2), new Rotation2d(Math.toRadians(90))));
    points.add(new Pose2d(new Translation2d(2, 0), new Rotation2d(Math.toRadians(180))));
    points.add(new Pose2d(new Translation2d(1.5, -1), new Rotation2d(Math.toRadians(270))));
    points.add(new Pose2d(new Translation2d(0, 0), new Rotation2d(0)));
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