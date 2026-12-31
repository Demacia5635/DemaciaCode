// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.demacia.kinematics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.demacia.utils.RobotCommon;
import frc.demacia.utils.chassis.Chassis;
import frc.demacia.utils.log.Log;
import frc.demacia.utils.motors.CloseLoopParam;

import static frc.demacia.kinematics.KinematicsConstants.*;

/** Add your docs here. */
public class DemaciaKinematics {

    private SwerveModuleState[] swerveStates = new SwerveModuleState[4];
    private Translation2d[] modulePositionOnTheRobot;
    private ChassisSpeeds lastSpeeds = new ChassisSpeeds();

    private final double steerLag;
    private final double moduleRadius;

    public DemaciaKinematics() {
        Chassis chassis = Chassis.getInstance();
        modulePositionOnTheRobot = chassis.getModuleLocations();

        swerveStates = new SwerveModuleState[modulePositionOnTheRobot.length];

        double radiusSum = 0;
        double steerLagSum = 0;
        boolean validSteerLag = true;

        for (int i = 0; i < swerveStates.length; i++) {
            swerveStates[i] = new SwerveModuleState();

            radiusSum += modulePositionOnTheRobot[i].getNorm();

            CloseLoopParam params = chassis.modules[i].getSteerPidFf();

            if (params.kP() > 0 && params.kV() > 0) {
                steerLagSum += params.kV() / params.kP();
            } else {
                validSteerLag = false;
            }
        }

        moduleRadius = radiusSum / swerveStates.length;

        steerLag = validSteerLag
            ? steerLagSum / swerveStates.length + 0.5 * RobotCommon.CYCLE_DT
            : 0;
    }

    public ChassisSpeeds toChassisSpeeds(SwerveModuleState[] swerveStates, double omegaFromGyro) {
        double sumVx = 0;
        double sumVy = 0;

        for (int i = 0; i < 4; i++) {
            double angleFromCenter = modulePositionOnTheRobot[i].getAngle().getRadians();
            double distanceFromCenter = modulePositionOnTheRobot[i].getNorm();
            double currentAngle = swerveStates[i].angle.getRadians();
            double moduleVx = swerveStates[i].speedMetersPerSecond * Math.cos(currentAngle);
            double moduleVy = swerveStates[i].speedMetersPerSecond * Math.sin(currentAngle);

            double chassisVx = moduleVx - (omegaFromGyro * distanceFromCenter
                    * Math.sin(currentAngle + (omegaFromGyro * 0.02) + angleFromCenter));
            double chassisVy = moduleVy + (omegaFromGyro * distanceFromCenter
                    * Math.cos(currentAngle + (omegaFromGyro * 0.02) + angleFromCenter));

            sumVx += chassisVx;
            sumVy += chassisVy;
        }
        return new ChassisSpeeds(sumVx / 4.0, sumVy / 4.0, omegaFromGyro);
    }

    public SwerveModuleState[] toSwerveModuleStates(ChassisSpeeds wantedSpeeds) {
        accelerationLimit(wantedSpeeds);

        ChassisSpeeds step = ChassisSpeeds.discretize(wantedSpeeds, RobotCommon.CYCLE_DT);
        
        double omega = step.omegaRadiansPerSecond;
        Translation2d v = new Translation2d(step.vxMetersPerSecond, step.vyMetersPerSecond);
        double speed = v.getNorm();

        if (speed > MIN_VELOCITY && omega != 0.0 && steerLag > 0) {
            double ratio = Math.min(1.0, Math.abs(omega) * moduleRadius / speed);

            double driveWeight = 0.5 * ratio * ratio;

            double driveLag = RobotCommon.CYCLE_DT;

            double lag = (1.0 - driveWeight) * steerLag + driveWeight * driveLag;

            double lead = MathUtil.clamp(omega * lag, -MAX_SKEW_COMPENSATION_ANGLE, MAX_SKEW_COMPENSATION_ANGLE);

            v = v.rotateBy(Rotation2d.fromRadians(-lead));
        }

        for (int i = 0; i < modulePositionOnTheRobot.length; i++) {

            Translation2d r = modulePositionOnTheRobot[i];

            Translation2d wheel = new Translation2d(
                    v.getX() - omega * r.getY(),
                    v.getY() + omega * r.getX());

            swerveStates[i] = new SwerveModuleState(
                    wheel.getNorm(),
                    wheel.getAngle());
        }

        factorModuleVelocities(swerveStates);

        Translation2d[] newModulePose = new Translation2d[] {
                new Translation2d(0.32, 0.27), //FRONT LEFT 
                new Translation2d(0.32, -0.27), //FRONT RIGHT 
                new Translation2d(-0.32, 0.27), //BACK LEFT 
                new Translation2d(-0.32, -0.27), //BACK RIGHT 
            };

        
        double distanceWeWant = newModulePose[0].getDistance(newModulePose[1]);

        for (int i = 0; i < 4; i++) {
            newModulePose[i] = newModulePose[i].plus(new Translation2d(Chassis.getInstance().getModuleStates()[i].speedMetersPerSecond * RobotCommon.CYCLE_DT, Chassis.getInstance().getModuleStates()[i].angle));
        }

        
        
        Log.log(newModulePose[0].getDistance(newModulePose[1]) - distanceWeWant + " dif1");

        return swerveStates;
    }

    private void factorModuleVelocities(SwerveModuleState[] swerveStates) {
        double maxVelocityCalculated = 0;
        for (int i = 0; i < swerveStates.length; i++) {
            double cur = Math.abs(swerveStates[i].speedMetersPerSecond);
            if (cur == 0)
                break;
            if (cur > maxVelocityCalculated)
                maxVelocityCalculated = cur;
        }
        double factor = MAX_ALLOWED_MODULE_VELOCITY / maxVelocityCalculated;

        if (factor >= 1)
            return;

        for (SwerveModuleState state : swerveStates) {
            state.speedMetersPerSecond = state.speedMetersPerSecond * factor;
        }
    }

    private void accelerationLimit(ChassisSpeeds speeds) {

        Translation2d speedsTranslation = new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        Translation2d lastSpeedsTranslation = new Translation2d(lastSpeeds.vxMetersPerSecond,
                lastSpeeds.vyMetersPerSecond);

        Translation2d deltaSpeedsTranslation = speedsTranslation.minus(lastSpeedsTranslation);

        Translation2d deltaSpeedsRotatedTranslation = deltaSpeedsTranslation;
        if (lastSpeedsTranslation.getNorm() > 0.01)
            deltaSpeedsRotatedTranslation = deltaSpeedsTranslation
                .rotateBy(lastSpeedsTranslation.getAngle().times(-1));

        Translation2d limitedDeltaSpeedsRotatedTranslation = new Translation2d(MathUtil.clamp(deltaSpeedsRotatedTranslation.getX(), -MAX_LINEAR_ACCEL*RobotCommon.CYCLE_DT, MAX_LINEAR_ACCEL*RobotCommon.CYCLE_DT), MathUtil.clamp(deltaSpeedsRotatedTranslation.getY(), -MAX_RADIAL_ACCEL*RobotCommon.CYCLE_DT, MAX_RADIAL_ACCEL*RobotCommon.CYCLE_DT));

        Translation2d limitedDeltaSpeedsTranslation = limitedDeltaSpeedsRotatedTranslation;
        if (lastSpeedsTranslation.getNorm() > 0.01)
            limitedDeltaSpeedsTranslation = limitedDeltaSpeedsRotatedTranslation.rotateBy(lastSpeedsTranslation.getAngle());

        Translation2d limitedSpeeds = lastSpeedsTranslation.plus(limitedDeltaSpeedsTranslation);
        
        speeds.vxMetersPerSecond = limitedSpeeds.getX();
        speeds.vyMetersPerSecond = limitedSpeeds.getY();

        lastSpeeds = new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond,
                speeds.omegaRadiansPerSecond);
    }
}