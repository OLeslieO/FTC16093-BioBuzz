package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;


@Configurable
public class FieldConstants {

    public static final double FIELD_SIZE = 141.5;

    public static final double MIRROR_X = FIELD_SIZE / 2.0;

    public static double BLUE_AIM_X = 84.0;
    public static double BLUE_AIM_Y = 70.75;

    public static double RED_AIM_X = 61.8;
    public static double RED_AIM_Y = 53.0;
    public static double RED_AIM_X_1 = 58.5;
    public static double RED_AIM_Y_1 = 87;


    public static int AIM_POINT_INDEX = 0;

    public static double AIM_SPLIT_Y = FIELD_SIZE / 2.0;

    public static double AIM_SPLIT_HYSTERESIS_IN = 5.0;

    public static void updateAimPointForY(double robotY) {
        if (robotY > AIM_SPLIT_Y + AIM_SPLIT_HYSTERESIS_IN) {
            AIM_POINT_INDEX = 1;
        } else if (robotY < AIM_SPLIT_Y - AIM_SPLIT_HYSTERESIS_IN) {
            AIM_POINT_INDEX = 0;
        }
    }

    public static int aimPointIndexForY(double robotY) {
        return robotY > AIM_SPLIT_Y ? 1 : 0;
    }

    public static void toggleAimPoint() {
        AIM_POINT_INDEX = AIM_POINT_INDEX == 0 ? 1 : 0;
    }

    private FieldConstants() {
    }
}
