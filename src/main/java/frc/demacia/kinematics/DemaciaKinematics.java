// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.demacia.kinematics;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.demacia.utils.RobotCommon;
import frc.demacia.utils.chassis.Chassis;
import frc.demacia.utils.log.Log;

import static frc.demacia.kinematics.KinematicsConstants.*;

/** Add your docs here. */
public class DemaciaKinematics {

    private SwerveModuleState[] swerveStates = new SwerveModuleState[4];
    private Pose2d startRobotPosition;
    private Translation2d[] modulePositionOnTheRobot;
    private SwerveModuleState[] lastStates = new SwerveModuleState[4];
    private ChassisSpeeds lastSpeeds = new ChassisSpeeds();

    public DemaciaKinematics(Translation2d... modulePositionOnTheRobot) {
        this.startRobotPosition = Pose2d.kZero;
        this.modulePositionOnTheRobot = modulePositionOnTheRobot;
        for (int i = 0; i < this.modulePositionOnTheRobot.length; i++) {
            swerveStates[i] = new SwerveModuleState();
            lastStates[i] = new SwerveModuleState();
        }

    }

    /**
     * transforms from chassis speeds to swerve module states (speeds in field
     * relative)
     * 
     * @param fieldRelWantedSpeeds  in field relative speeds
     * @param fieldRelCurrentSpeeds in field relative speeds
     * @param currentGyroAngle      in Rotation2d
     * 
     */
    public SwerveModuleState[] toSwerveModuleStatesWithLimit(ChassisSpeeds fieldRelWantedSpeeds,
            ChassisSpeeds fieldRelCurrentSpeeds, Rotation2d currentGyroAngle) {

        ChassisSpeeds limitedWantedVel = limitVelocities(fieldRelWantedSpeeds, fieldRelCurrentSpeeds);
        limitedWantedVel = ChassisSpeeds.fromFieldRelativeSpeeds(limitedWantedVel, currentGyroAngle);
        swerveStates = toSwerveModuleStates(limitedWantedVel);
        return swerveStates;
    }

    private ChassisSpeeds chassisFromRest(double currentV, double wantedV, ChassisSpeeds wantedSpeeds) {

        if (wantedV < MIN_VELOCITY) { // target is standing
            return new ChassisSpeeds(0, 0, wantedSpeeds.omegaRadiansPerSecond);
        } else { // target is moving
            // we are moving to the required heading and accelerating, no radial limit
            double ratio = MathUtil.clamp(wantedV, currentV, currentV + MAX_DELTA_V) / wantedV;
            return new ChassisSpeeds(wantedSpeeds.vxMetersPerSecond * ratio, wantedSpeeds.vyMetersPerSecond * ratio,
                    wantedSpeeds.omegaRadiansPerSecond);
        }
    }

    private double optimizeAngleChange(double alpha) {
        return alpha > MIN_REVERSE_ANGLE ? alpha - Math.PI : alpha + Math.PI;

    }

    private ChassisSpeeds limitVelocities(ChassisSpeeds wantedSpeeds, ChassisSpeeds currentSpeeds) {
        double currentVelocity = Math.hypot(currentSpeeds.vxMetersPerSecond, currentSpeeds.vyMetersPerSecond);
        double wantedVelocity = Math.hypot(wantedSpeeds.vxMetersPerSecond, wantedSpeeds.vyMetersPerSecond);

        if (currentVelocity < MIN_VELOCITY) { // we are standing
            return chassisFromRest(currentVelocity, wantedVelocity, wantedSpeeds);
        }

        if (wantedVelocity < MIN_VELOCITY) { // target is stop
            // just deaccelrate to stop
            double ratio = Math.max(currentVelocity - MAX_DELTA_V, wantedVelocity) / currentVelocity;
            return new ChassisSpeeds(currentSpeeds.vxMetersPerSecond * ratio, currentSpeeds.vyMetersPerSecond * ratio,
                    wantedSpeeds.omegaRadiansPerSecond);
        }
        // we are moving and target is moving
        double currentVelocityHeading = Math.atan2(currentSpeeds.vyMetersPerSecond, currentSpeeds.vxMetersPerSecond);
        double targetVelocityHeading = Math.atan2(wantedSpeeds.vyMetersPerSecond, wantedSpeeds.vxMetersPerSecond);
        double velocityHeadingDiff = MathUtil.angleModulus(targetVelocityHeading - currentVelocityHeading);
        double targetVelocity = wantedVelocity;

        if (Math.abs(velocityHeadingDiff) < MAX_FAST_TURN_ANGLE) { // small heading change
            // accelerate to target v
            targetVelocity = MathUtil.clamp(targetVelocity, currentVelocity - MAX_DELTA_V,
                    currentVelocity + MAX_DELTA_V);
        } else if (Math.abs(velocityHeadingDiff) > MIN_REVERSE_ANGLE) { // optimization - deaccdelerate and turn the
                                                                        // other way

            targetVelocity = currentVelocity - MAX_DELTA_V;
            velocityHeadingDiff = optimizeAngleChange(velocityHeadingDiff);

        } else {
            targetVelocity = MathUtil.clamp(Math.min(MAX_ROTATION_VELOCITY, targetVelocity),
                    currentVelocity - MAX_DELTA_V, currentVelocity + MAX_DELTA_V);
        }

        if (targetVelocity < MIN_VELOCITY) {
            return new ChassisSpeeds(0, 0, wantedSpeeds.omegaRadiansPerSecond);
        }
        // calculate the maximum heading change using the target velocity and allowed
        // radial acceleration
        double maxAngleChange = (MAX_RADIAL_ACCEL / targetVelocity) * RobotCommon.CYCLE_DT;
        // set the target angle
        velocityHeadingDiff = MathUtil.clamp(velocityHeadingDiff, -maxAngleChange, maxAngleChange);
        targetVelocityHeading = currentVelocityHeading + velocityHeadingDiff;

        // return the speeds - using target velocity and target angle
        return new ChassisSpeeds(targetVelocity * Math.cos(targetVelocityHeading),
                targetVelocity * Math.sin(targetVelocityHeading),
                wantedSpeeds.omegaRadiansPerSecond);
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

    /**
     * transforms from chassis speeds to swerve module states (speeds in field
     * relative)
     * 
     * @param wantedSpeeds to the robot field relative
     * 
     * @return the swerve module states for each of the modules to get to the speeds
     * 
     */
    public SwerveModuleState[] toSwerveModuleStates(ChassisSpeeds wantedSpeeds) {

        accelerationLimit(wantedSpeeds);

        double omega = wantedSpeeds.omegaRadiansPerSecond;

        ChassisSpeeds robotRelWantedSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(wantedSpeeds,
                Chassis.getInstance().getGyroAngle());

        for (int i = 0; i < modulePositionOnTheRobot.length; i++) {
            double moduleAngleFromCenter = modulePositionOnTheRobot[i].getAngle().getRadians();
            double moduleCurrentAngle = startRobotPosition.getRotation().getRadians();
            Translation2d velocityVector = new Translation2d(
                    robotRelWantedSpeeds.vxMetersPerSecond + omega * modulePositionOnTheRobot[i].getNorm()
                            * Math.sin(moduleCurrentAngle + omega * RobotCommon.CYCLE_DT + moduleAngleFromCenter),
                    robotRelWantedSpeeds.vyMetersPerSecond - omega * modulePositionOnTheRobot[i].getNorm()
                            * Math.cos(moduleCurrentAngle + omega * RobotCommon.CYCLE_DT + moduleAngleFromCenter));
            swerveStates[i] = new SwerveModuleState(velocityVector.getNorm(), new Rotation2d(
                    KinematicsUtilities.getAngleFromVector(velocityVector.getX(), velocityVector.getY())));
        }

        factorModuleVelocities(swerveStates);

        return swerveStates;
    }

    private void factorModuleVelocities(SwerveModuleState[] swerveStates) {
        double maxVelocityCalculated = 0;
        for (int i = 0; i < swerveStates.length; i++) {
            double cur = Math.abs(swerveStates[i].speedMetersPerSecond);
            if (cur == 0)
                return;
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
        // double something = speedsTranslation.rotateBy(lastSpeedsTranslation.getAngle()).getAngle().getRadians();

        // double radialAccel = Math.abs(deltaSpeedsRotatedTranslation.getY()) / RobotCommon.CYCLE_DT;
        // double linearAccel = Math.abs(deltaSpeedsRotatedTranslation.getX()) / RobotCommon.CYCLE_DT;

        // double radialVel = ((MAX_RADIAL_ACCEL < radialAccel) ? MAX_RADIAL_ACCEL : radialAccel) / speedsTranslation.getNorm();
        // Translation2d radialTranslation = new Translation2d(radialVel, speedsTranslation.getAngle().rotateBy(new Rotation2d(Math.signum(something) * 0.5 * Math.PI)));

        // double linearVel = ((linearAccel < MAX_LINEAR_ACCEL) ? linearAccel : MAX_LINEAR_ACCEL) / speedsTranslation.getNorm();
        // Translation2d linearVelTranslation = new Translation2d(linearVel, Rotation2d.k180deg.rotateBy(speedsTranslation.getAngle()));

        // // double minRaduis = Math.pow(speedsTranslation.getNorm(), 2) / MAX_RADIAL_ACCEL;
        // // double currRaduis = Math.pow(speedsTranslation.getNorm(), 2) / radialAccel;

        // // double radialOmega = (minRaduis > currRaduis) ? Math.sqrt(MAX_RADIAL_ACCEL / minRaduis)
        // //         : Math.sqrt(radialAccel / currRaduis);


        // // radialOmega *= Math.signum(
        // //         lastSpeedsTranslation.rotateBy(speedsTranslation.getAngle()).getAngle().getRadians());

        // // speedsTranslation.rotateBy(new Rotation2d(radialOmega * RobotCommon.CYCLE_DT));

        // lastSpeedsTranslation.plus(linearVelTranslation).plus(radialTranslation);

        
        speeds.vxMetersPerSecond = limitedSpeeds.getX();
        speeds.vyMetersPerSecond = limitedSpeeds.getY();
        if (deltaSpeedsRotatedTranslation.getX() > Math.abs(MAX_LINEAR_ACCEL*RobotCommon.CYCLE_DT) || deltaSpeedsRotatedTranslation.getY() > Math.abs(MAX_RADIAL_ACCEL*RobotCommon.CYCLE_DT)) Log.log(lastSpeedsTranslation + "speedsTranslation" + speedsTranslation + "limitedDeltaSpeedsTranslation" + limitedDeltaSpeedsTranslation + "limitedDeltaSpeedsRotatedTranslation" + limitedDeltaSpeedsRotatedTranslation + "deltaSpeedsRotatedTranslation" + deltaSpeedsRotatedTranslation + "deltaSpeedsTranslation" + deltaSpeedsTranslation + "limitedSpeeds" + limitedSpeeds);

        lastSpeeds = new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond,
                speeds.omegaRadiansPerSecond);
    }
}