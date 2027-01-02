// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.demacia.utils.chassis;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.demacia.RobotPose.RobotPose;
import frc.demacia.kinematics.DemaciaKinematics;
import frc.demacia.utils.Data;
import frc.demacia.utils.RobotCommon;
import frc.demacia.utils.log.Log;
import frc.demacia.utils.sensors.Cancoder;
import frc.demacia.utils.sensors.Pigeon;

public class Chassis extends SubsystemBase {

    private static Chassis instance;

    public static void initialize(ChassisConfig chassisConfig) {
        if (instance == null) {
            Chassis chassis = new Chassis(chassisConfig);
            instance = chassis;
            chassis.demaciaKinematics = new DemaciaKinematics();
        }
    }

    public static Chassis getInstance() {
        return instance;
    }

    private final ChassisConfig chassisConfig;

    public SwerveModule[] modules;
    public Pigeon gyro;
    
    private DemaciaKinematics demaciaKinematics;
    private boolean braking;
    private boolean speedsUpdated;

    private ChassisSpeeds lastSpeedsFieldRel = new ChassisSpeeds();
    private double lastAccelTime = Timer.getFPGATimestamp();

    private double lastOmega = 0;
    private double lastOmegaTime = Timer.getFPGATimestamp();

    private Chassis(ChassisConfig chassisConfig) {
        setName(getName());

        this.chassisConfig = chassisConfig;
        modules = new SwerveModule[4];
        Translation2d[] modulePositions = new Translation2d[4];
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(chassisConfig.swerveModuleConfig[i]);
            modulePositions[i] = chassisConfig.swerveModuleConfig[i].position;
            
            if (modulePositions[i].getNorm() == 0) {
                Log.log(getName() + " module location on the robot is 0");
            }

            if (chassisConfig.swerveModuleConfig[i].steerOffset == 0) {
                Log.log(getName() + " steer offset is 0");
            }
        }
        
        gyro = new Pigeon(chassisConfig.pigeonConfig);
        
        addLog();
    }

    public void addLog() {
        Log.putData("chassis/gyro angle", () -> getGyroAngle().getDegrees());

        SmartDashboard.putData("chassis/set coast",
                new InstantCommand(() -> setNeutralMode(false)).ignoringDisable(true));
        SmartDashboard.putData("chassis/set brake",
                new InstantCommand(() -> setNeutralMode(true)).ignoringDisable(true));
        SmartDashboard.putData("chassis/reset moduls", new InstantCommand(()-> resetMudolse()).ignoringDisable(true));
    }

    public void checkElectronics() {
        for (SwerveModule module : modules) {
            module.checkElectronics();
        }
    }

    public void setNeutralMode(boolean isBrake) {
        for (SwerveModule module : modules) {
            module.setNeutralMode(isBrake);
        }
    }

    public ChassisConfig getConfig() {
        return chassisConfig;
    }

    public void resetMudolse(){
        demaciaKinematics.reset();
        for (int i = 0; i < modules.length; i++) {
            modules[i].resetModule();
        }
    }

    public Cancoder[] getCancoders() {
        Cancoder[] cancoders = new Cancoder[modules.length];
        for (int i = 0; i < modules.length; i++) {
            cancoders[i] = modules[i].getCancoder();
        }
        return cancoders;
    }

    public Rotation2d getGyroAngle() {
        return gyro.getGyroAngle();
    }

    public Data<Angle> getGyroDegreeData() {
        return gyro.getCurrentYawDegreeData();
    }

    public double getGyroAngularVelocity() {
        return gyro.getZVelocity();
    }

    public void setGyroYaw(Rotation2d angle) {
        if (angle != null) {
            gyro.setYaw(angle.getDegrees());
        }
    }

    public void stop() {
        braking = false;
        demaciaKinematics.reset();
        for (SwerveModule i : modules) {
            i.stop();
        }
    }

    public void setSteerPower(double pow, int id) {
        modules[id].setSteerPower(pow);
    }

    public double getSteerVelocity(int id) {
        return modules[id].getSteerVel();
    }

    public double getSteerAcceleration(int id) {
        return modules[id].getSteerAccel();
    }

    public void setSteerPositions(double position) {
        setSteerPositions(new double[]{position, position, position, position});
    }

    public void setDrivePower(double pow, int id) {
        modules[id].setDrivePower(pow);
    }

    public void setDrivePower(double pow) {
        for (int i = 0; i < 4; i++)
            setDrivePower(pow, i);
    }

    public void setDriveVelocities(double[] velocities) {
        for (int i = 0; i < velocities.length; i++) {
            modules[i].setDriveVelocity(velocities[i]);
        }
    }

    public void setSpeedsFieldRel(ChassisSpeeds fieldRelSpeeds) {
        setSpeedsRobotRel(ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelSpeeds, getGyroAngle()));
    }

    public void setSpeedsRobotRel(ChassisSpeeds robotRelSpeeds) {
        SwerveModuleState[] states = demaciaKinematics.toSwerveModuleStates(robotRelSpeeds);
        speedsUpdated = true;
        braking = DemaciaKinematics.stopped(robotRelSpeeds);
        for (int i = 0; i < states.length; i++) {
            modules[i].setOptimizedState(states[i]);
        }

        if (RobotBase.isSimulation()) {
            double omega = demaciaKinematics.getAppliedOmega();
            gyro.getSimState().addYaw(Math.toDegrees(omega * RobotCommon.CYCLE_DT));
        }
    }

    public void setSteerPositions(double[] positions) {
        for (int i = 0; i < positions.length; i++) {
            modules[i].setSteerPosition(positions[i]);
        }
    }

    public void setModuleStates(SwerveModuleState[] states) {
        braking = false;
        demaciaKinematics.reset();
        for (int i = 0; i < states.length; i++) {
            modules[i].setState(states[i]);
        }
    }

    public double getMaxDriveVelocity() {
        return chassisConfig.maxDriveVelocity;
    }

    public double getMaxRotationalVelocity() {
        return chassisConfig.maxRotationalVelocity;
    }

    public Translation2d getVelocityAsVector() {
        return new Translation2d(
                getChassisSpeedsFieldRel().vxMetersPerSecond,
                getChassisSpeedsFieldRel().vyMetersPerSecond);
    }

    public ChassisSpeeds getSpeedsRobotRel() {
        return ChassisSpeeds.fromFieldRelativeSpeeds(getChassisSpeedsFieldRel(), getGyroAngle());
    }

    /**
     * Returns linear acceleration [ax, ay] in m/s² (field-relative)
     * and angular acceleration [alpha] in rad/s², derived from velocity delta.
     */
    public double[] getAcceleration() {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastAccelTime;

        ChassisSpeeds currentSpeedsFieldRel = getChassisSpeedsFieldRel();

        double ax = (currentSpeedsFieldRel.vxMetersPerSecond - lastSpeedsFieldRel.vxMetersPerSecond) / dt;
        double ay = (currentSpeedsFieldRel.vyMetersPerSecond - lastSpeedsFieldRel.vyMetersPerSecond) / dt;
        double aOmga = (currentSpeedsFieldRel.omegaRadiansPerSecond - lastSpeedsFieldRel.omegaRadiansPerSecond) / dt;

        lastSpeedsFieldRel = currentSpeedsFieldRel;
        lastAccelTime = now;

        return new double[]{ax, ay, aOmga};
    }

    /**
     * Returns angular acceleration (alpha) in rad/s² from the gyro.
     */
    public double getAngularAcceleration() {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastOmegaTime;

        double currentOmega = getGyroAngularVelocity();
        double alpha = (currentOmega - lastOmega) / dt;

        lastOmega = currentOmega;
        lastOmegaTime = now;

        return alpha;
    }

    public ChassisSpeeds getChassisSpeedsRobotRel() {
        return demaciaKinematics.toChassisSpeeds(
                getModuleStates(),
                getGyroAngularVelocity());
    }

    public ChassisSpeeds getChassisSpeedsFieldRel() {
        return ChassisSpeeds.fromRobotRelativeSpeeds(
                demaciaKinematics.toChassisSpeeds(getModuleStates(), getGyroAngularVelocity()),
                getGyroAngle());
    }

    public Translation2d getChassisSpeedsVector() {
        ChassisSpeeds s = getChassisSpeedsFieldRel();
        return new Translation2d(s.vxMetersPerSecond, s.vyMetersPerSecond);
    }

    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] res = new SwerveModulePosition[modules.length];
        for (int i = 0; i < modules.length; i++) {
            res[i] = modules[i].getModulePosition();
        }
        return res;
    }

    public Translation2d[] getModuleLocations() {
        Translation2d[] res = new Translation2d[modules.length];
        for (int i = 0; i < modules.length; i++) {
            res[i] = chassisConfig.swerveModuleConfig[i].position;
        }
        return res;
    }

    /** Approximate the shared sample time by the mean drive encoder time. Any invalid time propagates NaN. */
    public double getModuleTimeStamp() {
        double sum = 0;
        for (SwerveModule module : modules) {
            sum += module.getDriveTimestampSeconds();
        }
        return sum / modules.length;
    }

    public SwerveModuleState[] getModuleStates() {
        SwerveModuleState[] res = new SwerveModuleState[modules.length];
        for (int i = 0; i < modules.length; i++) {
            res[i] = modules[i].getState();
        }
        return res;
    }

    @Override
    public void periodic() {
        // A command may send zero once in end(). Never latch a partial braking speed.
        if (braking && !speedsUpdated) stop();
        speedsUpdated = false;
        if (DriverStation.isDisabled()) demaciaKinematics.reset();
        if (RobotPose.getInstance() != null) {
            RobotPose.getInstance().periodic();
        }
    }
}