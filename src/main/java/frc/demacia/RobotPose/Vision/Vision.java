// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.demacia.RobotPose.Vision;

import java.util.List;

import edu.wpi.first.math.geometry.Pose2d;

/** Add your docs here. */
public class Vision{

    private BaseVisionSource baseVisionSource;

    public Vision(BaseVisionSource baseVisionSource){
        this.baseVisionSource = baseVisionSource;
    }


    public Pose2d getPose(){
        return baseVisionSource.pose;
    }
}
