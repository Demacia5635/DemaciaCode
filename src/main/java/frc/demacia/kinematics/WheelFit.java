package frc.demacia.kinematics;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Regularized least squares for a single chassis twist q = (vx, vy, radius * omega).
 * Minimize n * ||q - requested||² + weight * sum((normal_i dot wheelVelocity_i)²).
 * The request term keeps the system positive definite even with four parallel wheels.
 * No iteration, history of errors or relative scaling between metres and radians.
 */
final class WheelFit {
    private final double radius;
    private final double[] rx, ry;

    WheelFit(Translation2d[] mounts) {
        double sum = 0;
        for (var mount : mounts) sum += mount.getNorm()*mount.getNorm();
        radius = Math.sqrt(sum / mounts.length);
        if (!(radius > 0)) throw new IllegalArgumentException("Missing swerve geometry");
        rx = new double[mounts.length];
        ry = new double[mounts.length];
        for (int i = 0; i < mounts.length; i++) {
            rx[i] = mounts[i].getX()/radius;
            ry[i] = mounts[i].getY()/radius;
        }
    }

    ChassisSpeeds solve(ChassisSpeeds wanted, Rotation2d[] axes, double weight) {
        // Symmetric normal matrix I + (weight/n) * A^T A.
        double xx = 1, yy = 1, zz = 1, xy = 0, xz = 0, yz = 0;
        double w = weight / rx.length;
        for (int i = 0; i < rx.length; i++) {
            double x = -axes[i].getSin(), y = axes[i].getCos();
            double z = rx[i]*y - ry[i]*x;
            xx += w*x*x;
            xy += w*x*y;
            xz += w*x*z;
            yy += w*y*y;
            yz += w*y*z;
            zz += w*z*z;
        }
        // Eliminate x, then y. Positive definiteness guarantees positive pivots.
        double bx = wanted.vxMetersPerSecond;
        double by = wanted.vyMetersPerSecond - xy*bx/xx;
        double bz = wanted.omegaRadiansPerSecond*radius - xz*bx/xx;
        yy -= xy*xy/xx;
        yz -= xy*xz/xx;
        zz -= xz*xz/xx;
        double z = (bz - yz*by/yy) / (zz - yz*yz/yy);
        double y = (by - yz*z)/yy;
        double x = (bx - xy*y - xz*z)/xx;
        return new ChassisSpeeds(x, y, z/radius);
    }
}
