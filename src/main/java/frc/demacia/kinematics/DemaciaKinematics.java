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
import frc.demacia.utils.motors.CloseLoopParam;

import static frc.demacia.kinematics.KinematicsConstants.*;

/**
 * Stateful 50 Hz setpoint generator. The only history is for acceleration and braking.
 * Module order must match the chassis configuration. All angles and rates use radians.
 */
public final class DemaciaKinematics {
    private static final double DT = RobotCommon.CYCLE_DT;
    private final Translation2d[] mounts;
    private final double[] steerTimes;
    private final double maxRadius;
    private final double steeringTime;
    private final LaunchRamp launch = new LaunchRamp();
    private final WheelFit fit;
    private final double[] rates;
    private final Rotation2d[] axes;
    private final boolean[] flipped;
    private ChassisSpeeds lastSpeeds = new ChassisSpeeds();
    private SwerveModuleState[] previous;
    private double appliedOmega;

    public DemaciaKinematics() {
        this(Chassis.getInstance().getModuleLocations(), i -> Chassis.getInstance().modules[i].getSteerPidFf());
    }

    DemaciaKinematics(Translation2d[] locations, java.util.function.IntFunction<CloseLoopParam> gains) {
        mounts = locations.clone();
        steerTimes = new double[mounts.length];
        rates = new double[mounts.length];
        axes = new Rotation2d[mounts.length];
        flipped = new boolean[mounts.length];
        double largest = 0;
        double total = 0;
        for (int i = 0; i < mounts.length; i++) {
            largest = Math.max(largest, mounts[i].getNorm());
            CloseLoopParam params = gains.apply(i);
            steerTimes[i] = params.kP() > 0 && params.kV() > 0 ? params.kV() / params.kP() : 0;
            total += steerTimes[i];
        }
        maxRadius = largest;
        steeringTime = Math.max(DT, total / mounts.length);
        fit = new WheelFit(mounts);
    }

    public void reset() {
        previous = null;
        appliedOmega = 0;
        lastSpeeds.vxMetersPerSecond = 0;
        lastSpeeds.vyMetersPerSecond = 0;
        lastSpeeds.omegaRadiansPerSecond = 0;
        launch.reset();
    }

    /** Commanded yaw rate after desaturation, used only for the existing simulated gyro. */
    public double getAppliedOmega() {
        return appliedOmega;
    }

    public ChassisSpeeds toChassisSpeeds(SwerveModuleState[] states, double omegaFromGyro) {
        double vx = 0, vy = 0;
        for (int i = 0; i < mounts.length; i++) {
            vx += states[i].speedMetersPerSecond * states[i].angle.getCos() + omegaFromGyro * mounts[i].getY();
            vy += states[i].speedMetersPerSecond * states[i].angle.getSin() - omegaFromGyro * mounts[i].getX();
        }
        return new ChassisSpeeds(vx / mounts.length, vy / mounts.length, omegaFromGyro);
    }

    public SwerveModuleState[] toSwerveModuleStates(ChassisSpeeds request) {
        Chassis chassis = Chassis.getInstance();
        SwerveModuleState[] measured = chassis.getModuleStates();
        for (int i = 0; i < rates.length; i++) rates[i] = chassis.getSteerVelocity(i);
        return toSwerveModuleStates(request, measured, rates);
    }

    /** The same calculation runs with hardware, simulation or recorded module measurements. */
    SwerveModuleState[] toSwerveModuleStates(ChassisSpeeds request,
            SwerveModuleState[] measured, double[] steerRates) {
        if (stopped(request)) return slowDown(measured);

        ChassisSpeeds speeds = new ChassisSpeeds(request.vxMetersPerSecond, request.vyMetersPerSecond,
                request.omegaRadiansPerSecond);
        boolean moving = launch.complete;
        launch.apply(speeds, measured, mounts, steeringTime);
        if (moving) {
            speeds.omegaRadiansPerSecond = limitRotation(lastSpeeds.omegaRadiansPerSecond,
                    speeds.omegaRadiansPerSecond, maxRadius);
        }
        accelerationLimit(speeds);

        // Compute the lead from the achievable yaw rate. Keep the limiter in request space.
        double peak = MAX_ALLOWED_MODULE_VELOCITY;
        for (Translation2d r : mounts) {
            peak = Math.max(peak, Math.hypot(speeds.vxMetersPerSecond - speeds.omegaRadiansPerSecond*r.getY(),
                    speeds.vyMetersPerSecond + speeds.omegaRadiansPerSecond*r.getX()));
        }
        double scale = MAX_ALLOWED_MODULE_VELOCITY / peak;
        ChassisSpeeds step = ChassisSpeeds.discretize(speeds.times(scale), DT);
        double omega = step.omegaRadiansPerSecond;
        Translation2d v = new Translation2d(step.vxMetersPerSecond, step.vyMetersPerSecond);
        SwerveModuleState[] states = new SwerveModuleState[mounts.length];
        Boolean groupFlip = commonDirection(v, omega, measured);
        for (int i = 0; i < mounts.length; i++) {
            Translation2d r = mounts[i];
            double lag = steerTimes[i] > 0 ? steerTimes[i] + DT/2 : 0;
            double lead = MathUtil.clamp(omega*lag, -MAX_SKEW_COMPENSATION_ANGLE, MAX_SKEW_COMPENSATION_ANGLE);
            Translation2d steer = v.rotateBy(Rotation2d.fromRadians(-lead))
                    .plus(new Translation2d(-omega*r.getY(), omega*r.getX()));
            Rotation2d current = measured[i].angle;
            double norm = steer.getNorm();
            Rotation2d target = norm < 1e-9 ? current : steer.getAngle();
            flipped[i] = groupFlip != null
                    ? groupFlip != (current.minus(measured[0].angle).getCos() < 0)
                    : preferReverse(target, norm, measured[i], steeringTime);
            if (flipped[i]) target = target.plus(Rotation2d.kPi);
            states[i] = new SwerveModuleState(0, target);
            axes[i] = predictAxis(current, target, steerRates[i]);
        }

        // All drive speeds come from one twist fitted to the rolling directions.
        // Keep steering aimed at the requested trajectory even when drive is attenuated.
        ChassisSpeeds feasible = fit.solve(step, axes, steeringTime / DT);
        for (int i = 0; i < mounts.length; i++) {
            Translation2d r = mounts[i];
            double along = (feasible.vxMetersPerSecond - feasible.omegaRadiansPerSecond*r.getY())*axes[i].getCos()
                    + (feasible.vyMetersPerSecond + feasible.omegaRadiansPerSecond*r.getX())*axes[i].getSin();
            states[i].speedMetersPerSecond = flipped[i] ? Math.min(0, along) : Math.max(0, along);
        }
        appliedOmega = omega * factorModuleVelocities(states);
        previous = copy(states);
        return states;
    }

    private static SwerveModuleState[] copy(SwerveModuleState[] states) {
        var result = new SwerveModuleState[states.length];
        for (int i = 0; i < states.length; i++)
            result[i] = new SwerveModuleState(states[i].speedMetersPerSecond, states[i].angle);
        return result;
    }

    private SwerveModuleState[] slowDown(SwerveModuleState[] measured) {
        launch.reset();
        if (previous == null) {
            previous = copy(measured);
            for (var state : previous) state.speedMetersPerSecond = 0;
        }
        double scale = brake(previous);
        lastSpeeds.vxMetersPerSecond *= scale;
        lastSpeeds.vyMetersPerSecond *= scale;
        lastSpeeds.omegaRadiansPerSecond *= scale;
        appliedOmega *= scale;
        return copy(previous);
    }

    // At a 90 degree turn nearly parallel wheel axes can straddle the flip boundary.
    // Fold mechanically reversed modules onto one axis, then choose the turn once.
    private Boolean commonDirection(Translation2d v, double omega, SwerveModuleState[] measured) {
        if (v.getNorm() < MIN_VELOCITY || Math.abs(omega)*maxRadius > Math.min(MAX_DELTA_V, v.getNorm()/2)) return null;
        Rotation2d base = measured[0].angle;
        double x = 0, y = 0, speed = 0;
        for (var state : measured) {
            double dot = state.angle.minus(base).getCos();
            if (Math.abs(dot) < Math.sqrt(0.5)) return null;
            double sign = Math.copySign(1, dot);
            x += sign*state.angle.getCos();
            y += sign*state.angle.getSin();
            speed += sign*state.speedMetersPerSecond;
        }
        var average = new SwerveModuleState(speed / measured.length, new Rotation2d(x,y));
        Rotation2d target = v.getAngle();
        return preferReverse(target, v.getNorm(), average, steeringTime);
    }

    static boolean preferReverse(Rotation2d target, double speed, SwerveModuleState current, double steeringTime) {
        double turn = Math.abs(target.minus(current.angle).getRadians());
        double brakeTime = Math.min(speed, Math.abs(current.speedMetersPerSecond)) / MAX_LINEAR_ACCEL;
        double bias = Math.atan2(brakeTime, steeringTime + brakeTime);
        return turn > Math.PI/2 + Math.copySign(bias, current.speedMetersPerSecond);
    }

    static Rotation2d predictAxis(Rotation2d current, Rotation2d target, double rate) {
        if (!Double.isFinite(rate)) return current;
        double error = target.minus(current).getRadians();
        double delta = MathUtil.clamp(rate*DT, Math.min(0,error), Math.max(0,error));
        return current.plus(Rotation2d.fromRadians(delta));
    }

    static double limitRotation(double previous, double requested, double radius) {
        if (radius <= 0) return requested;
        double delta = MAX_DELTA_V / radius;
        return previous + MathUtil.clamp(requested - previous, -delta, delta);
    }

    public static boolean stopped(ChassisSpeeds request) {
        return Math.abs(request.vxMetersPerSecond) < MIN_VELOCITY
                && Math.abs(request.vyMetersPerSecond) < MIN_VELOCITY
                && Math.abs(request.omegaRadiansPerSecond) < MIN_VELOCITY;
    }

    // Only for a normal release of the stick. Keep signed wheel ratios and angles.
    static double brake(SwerveModuleState[] states) {
        double peak = 0;
        for (var state : states) peak = Math.max(peak, Math.abs(state.speedMetersPerSecond));
        double scale = peak <= MAX_DELTA_V ? 0 : (peak - MAX_DELTA_V) / peak;
        for (var state : states) state.speedMetersPerSecond *= scale;
        return scale;
    }

    // Scale the entire requested twist from rest without waiting for an angle threshold.
    static final class LaunchRamp {
        private double elapsed, capacity;
        private boolean complete;

        void reset() {
            elapsed = capacity = 0;
            complete = false;
        }

        void apply(ChassisSpeeds request, SwerveModuleState[] measured, Translation2d[] mounts, double tau) {
            double vx = request.vxMetersPerSecond, vy = request.vyMetersPerSecond;
            double omega = request.omegaRadiansPerSecond;
            if (stopped(request)) {
                reset();
                return;
            }
            if (complete) return;
            double peak = 0, lateral = 0;
            for (int i = 0; i < mounts.length; i++) {
                double x = vx - omega * mounts[i].getY();
                double y = vy + omega * mounts[i].getX();
                peak = Math.max(peak, Math.hypot(x, y));
                Rotation2d angle = measured[i].angle;
                lateral = Math.max(lateral, Math.abs(y * angle.getCos() - x * angle.getSin()));
                // A brief zero command during a reversal does not imply a stationary chassis.
                if (elapsed == 0) capacity = Math.max(capacity, Math.abs(measured[i].speedMetersPerSecond));
            }
            elapsed += RobotCommon.CYCLE_DT;
            double alignment = MAX_DELTA_V / Math.max(MAX_DELTA_V, lateral);
            // In a pure spin, the wheels must turn tangent to their circles first.
            // Keep a positive acceleration even while the modules are turning.
            boolean spin = Math.hypot(vx, vy) < MIN_VELOCITY;
            double progress = spin ? alignment : Math.max(alignment, Math.min(1, elapsed / tau));
            capacity += MAX_DELTA_V * progress;
            if (capacity >= Math.min(peak, MAX_ALLOWED_MODULE_VELOCITY)) {
                complete = true;
                return;
            }
            double scale = capacity / peak;
            request.vxMetersPerSecond *= scale;
            request.vyMetersPerSecond *= scale;
            request.omegaRadiansPerSecond *= scale;
        }
    }

    static double factorModuleVelocities(SwerveModuleState[] swerveStates) {
        double maxVelocityCalculated = 0;
        for (var state : swerveStates)
            maxVelocityCalculated = Math.max(maxVelocityCalculated, Math.abs(state.speedMetersPerSecond));
        if (maxVelocityCalculated <= MAX_ALLOWED_MODULE_VELOCITY) return 1;
        double factor = MAX_ALLOWED_MODULE_VELOCITY / maxVelocityCalculated;

        for (var state : swerveStates) state.speedMetersPerSecond *= factor;
        return factor;
    }

    private void accelerationLimit(ChassisSpeeds speeds) {

        Translation2d goal = new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        Translation2d previous = new Translation2d(lastSpeeds.vxMetersPerSecond, lastSpeeds.vyMetersPerSecond);
        Rotation2d forward = previous.getNorm() > MIN_VELOCITY ? previous.getAngle() : Rotation2d.kZero;
        Translation2d delta = goal.minus(previous).rotateBy(forward.unaryMinus());
        Translation2d limitedSpeeds = previous.plus(new Translation2d(
                MathUtil.clamp(delta.getX(), -MAX_DELTA_V, MAX_DELTA_V),
                MathUtil.clamp(delta.getY(), -MAX_RADIAL_ACCEL * DT, MAX_RADIAL_ACCEL * DT)).rotateBy(forward));
        speeds.vxMetersPerSecond = limitedSpeeds.getX();
        speeds.vyMetersPerSecond = limitedSpeeds.getY();

        lastSpeeds = speeds;
    }
}
