package frc.demacia.vision;

import edu.wpi.first.math.geometry.Pose2d;
import frc.demacia.RobotPose.RobotPose;

public class ObjectDetection {

    public ObjectDetection() {
    }

    public Pose2d getRobotPose() {
        return RobotPose.getInstance().getEstimatedPose();
    }
}
