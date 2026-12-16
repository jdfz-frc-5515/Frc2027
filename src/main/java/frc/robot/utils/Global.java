package frc.robot.utils;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructPublisher;

public class Global {
    static int dt = -1;
    static int MAX_DT = 100;
    private static final StringPublisher infoPublisher = NetworkTableInstance.getDefault()
        .getStringTopic("INFO").publish();
    public static void update() {
        if (dt > 0) {
            dt--;
            if (dt <= 0) {
                infoPublisher.set("00000");
            }
        }
    } 

    // public static void onFoundAp() {
    //     infoPublisher.set("11111");
    //     dt = MAX_DT;
    // }

    public static void onRotationAdjusted() {
        infoPublisher.set("22222");
        dt = MAX_DT;
    }
}
