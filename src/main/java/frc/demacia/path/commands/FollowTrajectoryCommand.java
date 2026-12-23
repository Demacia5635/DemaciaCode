package frc.demacia.path.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.demacia.RobotPose.RobotPose;
import frc.demacia.path.DemaciaTrajectory;
import frc.demacia.utils.chassis.Chassis;

/** Drives the chassis along a {@link DemaciaTrajectory} until it is finished. */
public class FollowTrajectoryCommand extends Command {

    private final DemaciaTrajectory trajectory;
    private final Chassis chassis;

    public FollowTrajectoryCommand(DemaciaTrajectory trajectory) {
        this.chassis = Chassis.getInstance();
        this.trajectory = trajectory;
        addRequirements(chassis);
    }

    @Override
    public void initialize() {
        // The trajectory reads its pose from RobotPose, so that is the pose to reset
        RobotPose.getInstance().resetPose(trajectory.getStartPose());
        RobotPose.getInstance().setYaw(trajectory.getStartPose().getRotation());
        trajectory.start();
    }

    @Override
    public void execute() {
        ChassisSpeeds wantedSpeeds = trajectory.calculateChassisSpeeds(
                chassis.getChassisSpeedsFieldRel(), RobotPose.getInstance().getEstimatedPose());
        chassis.setSpeedsFieldRel(wantedSpeeds);
    }

    @Override
    public void end(boolean interrupted) {
        chassis.stop();
    }

    @Override
    public boolean isFinished() {
        return trajectory.isFinished();
    }
}
