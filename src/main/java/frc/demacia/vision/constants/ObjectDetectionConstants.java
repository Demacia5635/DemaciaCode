package frc.demacia.vision.constants;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

public final class ObjectDetectionConstants {
    private ObjectDetectionConstants() {}

    public static final String GAME_PIECE_NAME = "FUEL";
    public static final String CAMERA_NAME = "limelight";

    public static final Translation2d CAMERA_OFFSET = new Translation2d(-0.36, -0.23);
    public static final Rotation2d CAMERA_YAW = Rotation2d.fromDegrees(0);

    public static final double MAX_AGE_SECONDS = 0.25;
}
