package frc.robot.chassis;

import org.ejml.simple.SimpleMatrix;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.demacia.utils.motors.TalonFXConfig;
import frc.demacia.RobotPose.Vision.VisionConfig;
import frc.demacia.RobotPose.Vision.visionConfigs.LimelightTagCamera3dConfig;
import frc.demacia.RobotPose.Vision.visionConfigs.QuestConfig;
import frc.demacia.utils.chassis.ChassisConfig;
import frc.demacia.utils.chassis.Mk5nConstants;
import frc.demacia.utils.chassis.SwerveModuleConfig;
import frc.demacia.utils.motors.BaseMotorConfig.Canbus;
import frc.demacia.utils.sensors.CancoderConfig;
import frc.demacia.utils.sensors.PigeonConfig;

public class RobotCChassisConstants {
  public static final String NAME = "robot c Chassis";

  public static final int PIGEON_ID = 14;
  public static final Canbus CAN_BUS = Canbus.CANIvore;
  public static final Canbus PIGEON_CAN_BUS = Canbus.Rio;
  public static final double STEER_GEAR_RATIO = Mk5nConstants.STEER_GEAR_RATIO;
  public static final double DRIVE_GEAR_RATIO = Mk5nConstants.R2.driveGearRatio;
  public static final double WHEEL_DIAMETER = 0.0963;
  public static final double METERS_FROM_360_DEGS = Mk5nConstants.R2.metersFrom360Degs;
  public static final double MAX_DRIVE_VELOCITY = 5;
  public static final double RAMP_TIME_STEER = 0.25;

  public static final double STEER_KP = 5;
  public static final double STEER_KI = 0;
  public static final double STEER_KD = 0;
  public static final double STEER_KS = 0.35;
  public static final double STEER_KV = 0.38;
  public static final double STEER_KA = 0.01;

  public static final double DRIVE_KP = 1;
  public static final double DRIVE_KI = 0;
  public static final double DRIVE_KD = 0;
  public static final double DRIVE_KS = 0.15;
  public static final double DRIVE_KV = 2.4;
  public static final double DRIVE_KA = 0;

  public static final Translation2d[] MODULE_LOCATIONS = {
    new Translation2d(0.32, 0.27), //FRONT LEFT 
    new Translation2d(0.32, -0.27), //FRONT RIGHT 
    new Translation2d(-0.32, 0.27), //BACK LEFT 
    new Translation2d(-0.32, -0.27), //BACK RIGHT 
  };

  public static final SwerveModuleConfig[] modules = swerveModules(
      new double[] {
        0.010737865515199488, //FRONT LEFT
        0.6856894121848816, //FRONT RIGHT
        0.1303883669702795, //BACK LEFT
        -1.1366797638232602  //BACK RIGHT
      });

  public static final PigeonConfig PIGEON_CONFIG = new PigeonConfig(NAME + " pigeon", PIGEON_ID, PIGEON_CAN_BUS);

  public static final ChassisConfig CHASSIS_CONFIG = new ChassisConfig(
      NAME,
      modules,
      PIGEON_CONFIG);

  public static final Matrix<N3, N1> STATE_STD = new Matrix<>(new SimpleMatrix(new double[] { 0.05, 0.05, 0 }));

  public static final SwerveModuleConfig[] swerveModules(double[] offsets) {
    SwerveModuleConfig[] ans = new SwerveModuleConfig[4];
    for (int i = 0; i < 4; i++) {
      String name = "Error";
      switch (i) {
        case 0: name = "Front Left"; break;
        case 1: name = "Front Right"; break;
        case 2: name = "Back Left"; break;
        case 3: name = "Back Right"; break;
      }

      ans[i] = new SwerveModuleConfig(
          name,
          new TalonFXConfig(name + " Steer", i * 3 + 2, (i == 3) ? Canbus.CANIvore : Canbus.Rio)
              .withPID(STEER_KP, STEER_KI, STEER_KD, STEER_KS, STEER_KV, STEER_KA, 0, 0, 0)
              .withBrake(true)
              .withInvert(false)
              .withCurrent(40)
              .withRadiansMotor(STEER_GEAR_RATIO)
              .withRampTime(RAMP_TIME_STEER)
              .withDetectStall(20, 0.1, 0.5, 0.1),
          new TalonFXConfig(name + " Drive", i * 3 + 1, (i == 3) ? Canbus.CANIvore : Canbus.Rio)
              .withPID(DRIVE_KP, DRIVE_KI, DRIVE_KD, DRIVE_KS, DRIVE_KV, DRIVE_KA, 0, 0, 0)
              .withBrake(true)
              .withInvert(false)
              .withCurrent(40)
              .withMeterMotor(DRIVE_GEAR_RATIO, WHEEL_DIAMETER)
              .withDetectStall(20, 0.1, 0.5, 0.1),
          new CancoderConfig(name + " Cancoder", i * 3 + 3,(i == 3) ? Canbus.CANIvore : Canbus.Rio)
            .withInvert(false))
          .withPosion(MODULE_LOCATIONS[i])
          .withSteerOffset(offsets[i])
          .withMetersFrom360Degs(METERS_FROM_360_DEGS);
    }
    return ans;
  }

  public class VisionConstants {
    public static final String QUEST_NAME = "quest";
    public static final Transform3d QUEST_OFFSET = new Transform3d(
        new Translation3d(-0.245, -0.37, 0.0),  // TODO
        new Rotation3d(Math.toRadians(45), Math.toRadians(0), Math.toRadians(180)));  // TODO
    public static final Matrix<N3, N1> QUEST_STD = new Matrix<>(new SimpleMatrix(new double[] { 0.03, 0.03, 0.0 })); 
    public static final QuestConfig QUEST_CONFIG = new QuestConfig(QUEST_NAME, QUEST_OFFSET, QUEST_STD);

    public static final String ROBORIO_NAME = "roboio";
    public static final Transform3d ROBORIO_OFFSET = new Transform3d(
        new Translation3d(-0.325, -0.295, 0.305),  // TODO
        new Rotation3d(0.0, Math.toRadians(20.0), Math.toRadians(-90.0)));  // TODO
    public static final Matrix<N3, N1> ROBORIO_STD = new Matrix<>(new SimpleMatrix(new double[] { 0.03, 0.03, 0.0 })); 
    public static final LimelightTagCamera3dConfig ROBORIO_CONFIG = new LimelightTagCamera3dConfig(ROBORIO_NAME, ROBORIO_OFFSET, ROBORIO_STD);

    public static final VisionConfig visionConfig = new VisionConfig()
        .addSource(QUEST_CONFIG)
        .addSource(ROBORIO_CONFIG)
        ;
  }
}
