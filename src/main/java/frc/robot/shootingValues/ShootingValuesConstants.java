package frc.robot.shootingValues;

import edu.wpi.first.math.geometry.Translation2d;
import frc.demacia.utils.LookUpTable;
import frc.robot.Field;

public class ShootingValuesConstants {
    public static final LookUpTable LOOK_UP_TABLE = new LookUpTable(2);
    static {
        LOOK_UP_TABLE.add(0.93, 9.1, Math.toRadians(20));
        LOOK_UP_TABLE.add(2.16, 9.55,Math.toRadians(30));
        LOOK_UP_TABLE.add(2.43,9.8,Math.toRadians(40));
        LOOK_UP_TABLE.add(3.2,10,Math.toRadians(46));
        LOOK_UP_TABLE.add(3.6,10.6,Math.toRadians(48));
        LOOK_UP_TABLE.add(4.16,11,Math.toRadians(50));
    }
//[10.7, 0.873, 1.0]
    public static final Translation2d TURRET_POSE_ON_ROBOT = new Translation2d(0.24, 0);

    public static final Translation2d HUB_POSE_BLUE = Field.HubBlue.CENTER;
    public static final Translation2d HUB_POSE_RED = Field.HubRed.CENTER;

    public static final double PREDICTING_TIME = 0.04;
    public static final double MOTOR_VEL_TO_BALL_VEL = 0.48;

    public static final double SPIN_CORRECTION_GAIN = 0; //0.0001; //TODO
}
