package frc.robot;

import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.utils.Models.AprilTagCoordinate;

import java.util.Arrays;
import java.util.List;

public class Constants {
    public static Alliance alliance = Alliance.Red;

    // 填入 src/main/deploy/pathplanner/autos 下的自动名，留空则无自动
    public static String auto_path = "";

    public static Pose2d auto_start_pos =
        new Pose2d(new Translation2d(0, 0),
            Rotation2d.fromDegrees(alliance == Alliance.Red ? 0 : 180));

    public static String LIME_LIGHT_ARPIL_TAG_NAME_RIGHT = "limelight-right";
    public static String LIME_LIGHT_ARPIL_TAG_NAME_LEFT = "limelight-left";
    public static String LIME_LIGHT_ARPIL_TAG_NAME_FRONT = "limelight-front";

    public static class DriveConstants {
        public final static double kInnerDeadband = 0.004;
        public final static double kOuterDeadband = 0.98; // these were defined for the 1706 lib;
    }

    public static final class AutoConstants {
        // Path Following
        public static final double followPathTranslationkP = 14.;  
        public static final double followPathTranslationkI = 2.;  
        public static final double followPathTranslationkD = 0.;  

        public static final double followPathRotationkP = 10.;  
        public static final double followPathRotationkI = 2.;  
        public static final double followPathRotationkD = 0.;  

        public static final PathConstraints generatedPathCommandConstraints = new PathConstraints(  
                3.,
                3.,
                Units.degreesToRadians(540.),
                Units.degreesToRadians(720.));

        // Move To Pose
        public static final double moveToPoseTranslationkP = 3;  
        public static final double moveToPoseTranslationkI = 0.;  
        public static final double moveToPoseTranslationkD = 0.0;  

        public static final double moveToPoseRotationkP = 5;  
        public static final double moveToPoseRotationkI = 2.;  
        public static final double moveToPoseRotationkD = 0.;  

        public static final double moveToPoseRotationToleranceRadians = Units.degreesToRadians(3.);  
        public static final double moveToPoseTranslationToleranceMeters = 0.02;  

        public static final double maxMoveToSpeed = 3;  
        public static final double maxMoveToAngularVelocity = Units.degreesToRadians(200.);  

    }

    public static void initializeConstants() {
    }

    public static final class FieldConstants {
        // 场地换成 2027 后需要重新标定
        public static AprilTagCoordinate[] AprilTagCoordinates = new AprilTagCoordinate[] {
            // 战壕 (Trench) - 高度 35.00" (0.89m)
            new AprilTagCoordinate(1, 11.878, 7.425, 0.889, -1.0, 0.0, 0.0, 1.41), // 180.0°
            new AprilTagCoordinate(6, 11.878, 0.644, 0.889, -1.0, 0.0, 0.0, 1.41), // 180.0°
            new AprilTagCoordinate(7, 11.953, 0.644, 0.889, 1.0, 0.0, 0.0, 1.41), // 0.0°
            new AprilTagCoordinate(12, 11.953, 7.425, 0.889, 1.0, 0.0, 0.0, 1.41), // 0.0°
            // 中枢 (Hub) - 高度 44.25" (1.12m)
            new AprilTagCoordinate(2, 11.915, 4.638, 1.124, 0.0, 1.0, 0.0, 1.54), // 90.0°
            new AprilTagCoordinate(3, 11.312, 4.390, 1.124, -1.0, 0.0, 0.0, 1.54), // 180.0°
            new AprilTagCoordinate(4, 11.312, 4.035, 1.124, -1.0, 0.0, 0.0, 1.54), // 180.0°
            new AprilTagCoordinate(5, 11.915, 3.431, 1.124, 0.0, -1.0, 0.0, 1.54), // 270.0°
            new AprilTagCoordinate(8, 12.271, 3.431, 1.124, 0.0, -1.0, 0.0, 1.54), // 270.0°
            new AprilTagCoordinate(9, 12.519, 3.679, 1.124, 1.0, 0.0, 0.0, 1.54), // 0.0°
            new AprilTagCoordinate(10, 12.519, 4.035, 1.124, 1.0, 0.0, 0.0, 1.54), // 0.0°
            new AprilTagCoordinate(11, 12.271, 4.638, 1.124, 0.0, 1.0, 0.0, 1.54), // 90.0°
            // 哨站 (Outpost) - 高度 21.75" (0.55m)
            new AprilTagCoordinate(13, 16.533, 7.403, 0.552, -1.0, 0.0, 0.0, 0.93), // 180.0°
            new AprilTagCoordinate(14, 16.533, 6.972, 0.552, -1.0, 0.0, 0.0, 0.93), // 180.0°
            // 塔墙 (Tower Wall) - 高度 21.75" (0.55m)
            new AprilTagCoordinate(15, 16.533, 4.324, 0.552, -1.0, 0.0, 0.0, 0.93), // 180.0°
            new AprilTagCoordinate(16, 16.533, 3.892, 0.552, -1.0, 0.0, 0.0, 0.93), // 180.0°
            new AprilTagCoordinate(17, 4.663, 0.644, 0.889, 1.0, 0.0, 0.0, 1.41), // 0.0°
            new AprilTagCoordinate(18, 4.626, 3.431, 1.124, 0.0, -1.0, 0.0, 1.54), // 270.0°
            new AprilTagCoordinate(19, 5.229, 3.679, 1.124, 1.0, 0.0, 0.0, 1.54), // 0.0°
            new AprilTagCoordinate(20, 5.229, 4.035, 1.124, 1.0, 0.0, 0.0, 1.54), // 0.0°
            new AprilTagCoordinate(21, 4.626, 4.638, 1.124, 0.0, 1.0, 0.0, 1.54), // 90.0°
            new AprilTagCoordinate(22, 4.663, 7.425, 0.889, 1.0, 0.0, 0.0, 1.41), // 0.0°
            new AprilTagCoordinate(23, 4.588, 7.425, 0.889, -1.0, 0.0, 0.0, 1.41), // 180.0°
            new AprilTagCoordinate(24, 4.270, 4.638, 1.124, 0.0, 1.0, 0.0, 1.54), // 90.0°
            new AprilTagCoordinate(25, 4.022, 4.390, 1.124, -1.0, 0.0, 0.0, 1.54), // 180.0°
            new AprilTagCoordinate(26, 4.022, 4.035, 1.124, -1.0, 0.0, 0.0, 1.54), // 180.0°
            new AprilTagCoordinate(27, 4.270, 3.431, 1.124, 0.0, -1.0, 0.0, 1.54), // 270.0°
            new AprilTagCoordinate(28, 4.588, 0.644, 0.889, -1.0, 0.0, 0.0, 1.41), // 180.0°
            new AprilTagCoordinate(29, 0.008, 0.666, 0.552, 1.0, 0.0, 0.0, 0.93), // 0.0°
            new AprilTagCoordinate(30, 0.008, 1.098, 0.552, 1.0, 0.0, 0.0, 0.93), // 0.0°
            new AprilTagCoordinate(31, 0.008, 3.746, 0.552, 1.0, 0.0, 0.0, 0.93), // 0.0°
            new AprilTagCoordinate(32, 0.008, 4.178, 0.552, 1.0, 0.0, 0.0, 0.93), // 0.0°

        };

        //排除掉1,3,4,6,17，19，20，22号八个看不到的Tag;排除trench上AP（只有一个）
        public static final List<Integer> usableAprilTagIDs = Arrays.asList(
                //2,5,7,8,9,10,11,12,13,14,15,16,18, 21, 23, 24, 25, 26, 27,28, 29, 30, 31, 32
                2,5,8,9,10,11,13,14,15,16,18, 21, 24, 25, 26, 27, 29, 30, 31, 32
        );
    }
}
