package frc.robot.chassis;

import org.ejml.simple.SimpleMatrix;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.demacia.utils.motors.TalonFXConfig;
import frc.demacia.RobotPose.Vision.VisionConfig;
import frc.demacia.RobotPose.Vision.visionConfigs.LimelightTagCamera3dConfig;
import frc.demacia.RobotPose.Vision.visionConfigs.QuestConfig;
import frc.demacia.utils.chassis.ChassisConfig;
import frc.demacia.utils.chassis.SwerveModuleConfig;
import frc.demacia.utils.motors.BaseMotorConfig.Canbus;
import frc.demacia.utils.sensors.CancoderConfig;
import frc.demacia.utils.sensors.PigeonConfig;

public class Mk4iChassisConstants {
  public static final String NAME = "Mk4i Chassis";

  public static final int PIGEON_ID = 14;
  public static final Canbus CAN_BUS = Canbus.Rio;
  public static final Canbus PIGEON_CAN_BUS = Canbus.Rio;
  public static final double STEER_GEAR_RATIO = 150.0 / 7.0; 
  public static final double DRIVE_GEAR_RATIO = 8.14; 
  public static final double WHEEL_DIAMETER = 4 * 0.0254; 

  public static final double STEER_KP = 6;
  public static final double STEER_KI = 0;
  public static final double STEER_KD = 0;
  public static final double STEER_KS = 0.07718;
  public static final double STEER_KV = 0.3707;
  public static final double STEER_KA = 0.00589;

  public static final double DRIVE_KP = 1;
  public static final double DRIVE_KI = 0;
  public static final double DRIVE_KD = 0;
  public static final double DRIVE_KS = 0.09053;
  public static final double DRIVE_KV = 2.71729;
  public static final double DRIVE_KA = 0.06453;

  public static final double MAX_DRIVE_VELOCITY = 5; 
  public static final double RAMP_TIME_STEER = 0.25; 

  public static final Translation2d[] MODULE_LOCATIONS = {
    new Translation2d(0.4, 0.36), //FRONT LEFT 
    new Translation2d(0.4, -0.36), //FRONT RIGHT 
    new Translation2d(-0.4, 0.36), //BACK LEFT 
    new Translation2d(-0.4, -0.36), //BACK RIGHT 
  };

  public static final SwerveModuleConfig[] modules = swerveModules(
      new double[] {
        1.3499030933393643, //FRONT LEFT
        2.408349836980457, //FRONT RIGHT
        1.7211264440076894, //BACK LEFT
        0.48473792897186263 //BACK RIGHT
      });

  public static final PigeonConfig PIGEON_CONFIG = new PigeonConfig(NAME + " pigeon", PIGEON_ID, PIGEON_CAN_BUS);

  public static final ChassisConfig CHASSIS_CONFIG = new ChassisConfig(
      NAME,
      modules,
      PIGEON_CONFIG);

  public static final Matrix<N3, N1> STATE_STD = new Matrix<>(new SimpleMatrix(new double[] { 0.3, 0.3, 0 })); 

  public static final double METERS_FROM_360_DEGS = 0.1623;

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
          new TalonFXConfig(name + " Steer", i * 3 + 2, CAN_BUS)
              .withPID(STEER_KP, STEER_KI, STEER_KD, STEER_KS, STEER_KV, STEER_KA, 0, 0, 0)
              .withBrake(true)
              .withInvert(true)
              .withCurrent(40)
              .withRadiansMotor(STEER_GEAR_RATIO)
              .withRampTime(RAMP_TIME_STEER)
              .withDetectStall(20, 0.1, 0.5, 0.1),
          new TalonFXConfig(name + " Drive", i * 3 + 1, CAN_BUS)
              .withPID(DRIVE_KP, DRIVE_KI, DRIVE_KD, DRIVE_KS, DRIVE_KV, DRIVE_KA, 0, 0, 0)
              .withBrake(true)
              .withCurrent(40)
              .withMeterMotor(DRIVE_GEAR_RATIO, WHEEL_DIAMETER)
              .withDetectStall(20, 0.1, 0.5, 0.1),
          new CancoderConfig(name + " Cancoder", i * 3 + 3, CAN_BUS)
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
        new Translation3d(0, 0, 0.0),  // TODO
        new Rotation3d(Math.toRadians(0), Math.toRadians(0), Math.toRadians(0)));  // TODO
    public static final Matrix<N3, N1> QUEST_STD = new Matrix<>(new SimpleMatrix(new double[] { 0.03, 0.03, 0.0 })); 
    public static final QuestConfig QUEST_CONFIG = new QuestConfig(QUEST_NAME, QUEST_OFFSET, QUEST_STD);

    public static final String ROBORIO_NAME = "limelight";
    public static final Transform3d ROBORIO_OFFSET = new Transform3d(
        new Translation3d(0, 0, 0),  // TODO
        new Rotation3d(0.0, Math.toRadians(0), Math.toRadians(0)));  // TODO
    public static final Matrix<N3, N1> ROBORIO_STD = new Matrix<>(new SimpleMatrix(new double[] { 0.03, 0.03, 0.0 })); 
    public static final LimelightTagCamera3dConfig ROBORIO_CONFIG = new LimelightTagCamera3dConfig(ROBORIO_NAME, ROBORIO_OFFSET, ROBORIO_STD);

    public static final VisionConfig visionConfig = new VisionConfig()
        .addSource(QUEST_CONFIG)
        .addSource(ROBORIO_CONFIG)
        ;
  }
}
