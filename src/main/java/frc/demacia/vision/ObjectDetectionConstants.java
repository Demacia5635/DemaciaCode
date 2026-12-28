package frc.demacia.vision;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

public final class ObjectDetectionConstants {
    private ObjectDetectionConstants() {}

    public static final String GAME_PIECE_NAME = "FUEL";
    public static final String CAMERA_NAME = "limelight";

    public static final Translation2d CAMERA_OFFSET = new Translation2d(-0.36, -0.23);
    public static final Rotation2d CAMERA_YAW = Rotation2d.fromDegrees(0);
    public static final double PITCH = Math.toRadians(20);

    public static final int IMAGE_WIDTH = 640;
    public static final int IMAGE_HEIGHT = 480;
    public static final double HORIZONTAL_FOV_DEGREES = 62.5;
    public static final double VERTICAL_FOV_DEGREES = 48.9;

    public static final double CENTER_X = IMAGE_WIDTH / 2.0;
    public static final double CENTER_Y = IMAGE_HEIGHT / 2.0;
    public static final double FX = CENTER_X / Math.tan(Math.toRadians(HORIZONTAL_FOV_DEGREES / 2));
    public static final double FY = CENTER_Y / Math.tan(Math.toRadians(VERTICAL_FOV_DEGREES / 2));

    public static final double MAX_AGE_SECONDS = 0.25;
}
