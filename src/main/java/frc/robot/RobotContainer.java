package frc.robot;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.demacia.utils.controller.CommandController;
import frc.demacia.utils.controller.CommandController.ControllerType;
import frc.demacia.utils.log.Log;
import frc.demacia.utils.motors.TalonFXConfig;
import frc.demacia.utils.motors.TalonFXMotor;
import frc.demacia.utils.motors.BaseMotorConfig.Canbus;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.demacia.RobotPose.RobotPose;
import frc.demacia.utils.chassis.Chassis;
import frc.demacia.utils.chassis.DriveCommand;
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

  // private Intake intake;
  // private Shinua shinua;
  // private Turret turret;
  // private Shooter shooter;
  public static DriveCommand driveCommand;


  public static final double STEER_GEAR_RATIO = 150.0 / 7.0;

  public static final double STEER_KP = 6;
  public static final double STEER_KI = 0;
  public static final double STEER_KD = 0;
  public static final double STEER_KS = 0.07718;
  public static final double STEER_KV = 0.3707;
  public static final double STEER_KA = 0.00589;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    SmartDashboard.putData("RC", this);
    // Chassis.initialize(RobotCChassisConstants.CHASSIS_CONFIG);
    // driveCommand = new DriveCommand(Chassis.getInstance(), controller);
    // intake = Intake.getInstance();
    // shinua = Shinua.getInstance();
    // turret = Turret.getInstance();
    // shooter = Shooter.getInstance();

    // RobotPose.initialize(
    //   RobotCChassisConstants.STATE_STD, 
    //   RobotCChassisConstants.VisionConstants.visionConfig);

    new TalonFXMotor(
      new TalonFXConfig("Steer", 2, Canbus.Rio)
              .withPID(STEER_KP, STEER_KI, STEER_KD, STEER_KS, STEER_KV, STEER_KA, 0, 0, 0)
              .withBrake(true)
              .withInvert(true)
              .withCurrent(40)
              .withRadiansMotor(STEER_GEAR_RATIO)
              .withDetectStall(0.5, 10, 5, 4)
    );
    Log.log("222222222222");
    Log.log("222222222222");
    Log.log("222222222222");
    Log.log("222222222222");
    Log.log("222222222222");
    Log.log("222222222222");
    Log.log("222222222222");
    Log.log("222222222222");

    configureBindings();
    setDefaultCommands();
    setController();
  }

  private void configureBindings() {

  }

  private void setDefaultCommands() {
    // Chassis.getInstance().setDefaultCommand(driveCommand);
    // intake.setDefaultCommand(new IntakeCommand());
    // shinua.setDefaultCommand(new ShinuaCommand());
    // turret.setDefaultCommand(new TurretCommand());
    // shooter.setDefaultCommand(new ShooterCommand());
  }

  private void setController() {
    // SmartDashboard.putData("SHOOTING", new InstantCommand(() -> {
    //   intake.setState(IntakeConstants.IntakeStates.SHOOTING);
    //   shinua.setState(ShinuaConstants.ShinuaStates.SHOOTING);
    //   turret.setState(TurretConstants.TurretStates.SHOOTING);
    //   shooter.setState(ShooterConstants.ShooterStates.SHOOTING);
    // }));
    // SmartDashboard.putData("INTAKING", new InstantCommand(() -> {
    //   intake.setState(IntakeConstants.IntakeStates.INTAKING);
    //   shinua.setState(ShinuaConstants.ShinuaStates.NO_MECANUM);
    //   turret.setState(TurretConstants.TurretStates.SHOOTING);
    //   shooter.setState(ShooterConstants.ShooterStates.TRANCH);
    // }));
    // SmartDashboard.putData("ready to shoot", new InstantCommand(() -> {
    //   intake.setState(IntakeConstants.IntakeStates.CLOSED);
    //   shinua.setState(ShinuaConstants.ShinuaStates.NOT_SHOOTING);
    //   turret.setState(TurretConstants.TurretStates.SHOOTING);
    //   shooter.setState(ShooterConstants.ShooterStates.TRANCH);
    // }));
    // SmartDashboard.putData("IDLE", new InstantCommand(() -> {
    //   intake.setState(intake.IDLE_STATE);
    //   shinua.setState(shinua.IDLE_STATE);
    //   turret.setState(turret.IDLE_STATE);
    //   shooter.setState(shooter.IDLE_STATE);
    // }));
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