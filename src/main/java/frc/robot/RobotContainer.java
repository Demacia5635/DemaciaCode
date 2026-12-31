package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.controller.CommandController.ControllerType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.demacia.RobotPose.RobotPose;
import frc.demacia.utils.chassis.Chassis;
import frc.demacia.utils.chassis.DriveCommand;
import frc.robot.chassis.Mk4iChassisConstants;
import frc.robot.chassis.RobotCChassisConstants;
import frc.robot.intake.subsystems.Intake;
import frc.robot.intake.IntakeConstants;
import frc.robot.intake.commands.IntakeCommand;
import frc.robot.shinua.subsystems.Shinua;
import frc.robot.shinua.ShinuaConstants;
import frc.robot.shinua.commands.ShinuaCommand;
import frc.robot.turret.subsystems.Turret;
import frc.robot.turret.TurretConstants;
import frc.robot.turret.commands.TurretCommand;
import frc.robot.shooter.subsystems.Shooter;
import frc.robot.shooter.ShooterConstants;
import frc.robot.shooter.commands.ShooterCommand;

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

  private Intake intake;
  private Shinua shinua;
  private Turret turret;
  private Shooter shooter;
  public static DriveCommand driveCommand;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    SmartDashboard.putData("RC", this);
    Chassis.initialize(Mk4iChassisConstants.CHASSIS_CONFIG);
    driveCommand = new DriveCommand(Chassis.getInstance(), controller);
    // intake = Intake.getInstance();
    // shinua = Shinua.getInstance();
    // turret = Turret.getInstance();
    // shooter = Shooter.getInstance();

    RobotPose.initialize(
      Mk4iChassisConstants.STATE_STD, 
      Mk4iChassisConstants.VisionConstants.visionConfig);

    configureBindings();
    setDefaultCommands();
    setController();
  }

  private void configureBindings() {

  }

  private void setDefaultCommands() {
    Chassis.getInstance().setDefaultCommand(driveCommand);
    // intake.setDefaultCommand(new IntakeCommand());
    // shinua.setDefaultCommand(new ShinuaCommand());
    // turret.setDefaultCommand(new TurretCommand());
    // shooter.setDefaultCommand(new ShooterCommand());
  }

  private void setController() {
    // controller.upButton().onTrue(new InstantCommand(() -> {
    //   intake.setState(IntakeConstants.IntakeStates.INTAKING);
    //   shinua.setState(ShinuaConstants.ShinuaStates.SHOOTING);
    //   turret.setState(TurretConstants.TurretStates.SHOOTING);
    //   shooter.setState(ShooterConstants.ShooterStates.SHOOTING);})
    //   .ignoringDisable(true));
    // controller.downButton().onTrue(new InstantCommand(() -> {
    //   intake.setState(IntakeConstants.IntakeStates.INTAKING);
    //   shinua.setState(ShinuaConstants.ShinuaStates.NO_MECANUM);
    //   turret.setState(turret.IDLE_STATE);
    //   shooter.setState(shooter.IDLE_STATE);})
    //   .ignoringDisable(true));
    // controller.rightButton().onTrue(new InstantCommand(() -> {
    //   intake.setState(IntakeConstants.IntakeStates.CLOSED);
    //   shinua.setState(ShinuaConstants.ShinuaStates.NOT_SHOOTING);
    //   turret.setState(TurretConstants.TurretStates.SHOOTING);
    //   shooter.setState(ShooterConstants.ShooterStates.TRANCH);})
    //   .ignoringDisable(true));
    // controller.leftButton().onTrue(new InstantCommand(() -> {
    //   intake.setState(intake.IDLE_STATE);
    //   shinua.setState(shinua.IDLE_STATE);
    //   turret.setState(turret.IDLE_STATE);
    //   shooter.setState(shooter.IDLE_STATE);})
    //   .ignoringDisable(true));
    // controller.povDown().onTrue(new InstantCommand(() -> {
    //   intake.setState(IntakeConstants.IntakeStates.POOPING);
    //   shinua.setState(ShinuaConstants.ShinuaStates.POOPING);
    //   turret.setState(turret.IDLE_STATE);
    //   shooter.setState(shooter.IDLE_STATE);})
    //   .ignoringDisable(true));
    // controller.povLeft().onTrue(new InstantCommand(() -> {
    //   shinua.setState(ShinuaConstants.ShinuaStates.ONLY_MECACOM);
    // }).ignoringDisable(true));
    controller.getPS().onTrue(new InstantCommand(() -> 
      RobotPose.getInstance().setYaw(Rotation2d.kZero))
      .ignoringDisable(true));
    controller.getTouchPad().onTrue(new InstantCommand(() -> 
      RobotPose.getInstance().setYaw(Rotation2d.kPi))
      .ignoringDisable(true));
    controller.leftBumper().onTrue(new InstantCommand(() -> driveCommand.invertPrecisionMode()));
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
    // if (RobotBase.isSimulation()) return new OdometryTest(Chassis.getInstance());
    // return (new RunCommand(() -> Chassis.getInstance().setSpeedsFieldRel(
    //   new ChassisSpeeds(1, 0, 0.1)), 
    //   Chassis.getInstance()).withTimeout(2))
    // .andThen(new RunCommand(() -> Chassis.getInstance().setSpeedsFieldRel(
    //   new ChassisSpeeds(0, 1, 1)), 
    //   Chassis.getInstance()).withTimeout(2))
    // .andThen(new RunCommand(() -> Chassis.getInstance().setSpeedsFieldRel(
    //   new ChassisSpeeds(-1, 0, -0.5)), 
    //   Chassis.getInstance()).withTimeout(2))
    // .andThen(new RunCommand(() -> Chassis.getInstance().setSpeedsFieldRel(
    //   new ChassisSpeeds(0, -1, -1)), 
    //   Chassis.getInstance()).withTimeout(2))
    //   .andThen(new InstantCommand(() -> Chassis.getInstance().stop(), 
    //     Chassis.getInstance()));
    return null;
  }
}
