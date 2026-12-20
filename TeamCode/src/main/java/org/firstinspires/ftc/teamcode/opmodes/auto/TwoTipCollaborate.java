package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Configurable
@Autonomous(name = "TwoTipCollaborate", group = "main")
public class TwoTipCollaborate extends TipAutoBase {

    public static FieldPoint SHOOT_TOP_FALCON = new FieldPoint(47.83, 124.0, 90);
    public static FieldPoint FLOWER_TOP_PREP = new FieldPoint(47.83, 119.12, 90);
    public static FieldPoint SHOOT_BOT = new FieldPoint(40.0, 8.94, 90);
    public static FieldPoint CTRL_BOT_TO_PARK = new FieldPoint(12.9103, 64.5362, 0);

    @Override
    public Command runAutoCommand() {
        Pose load = LOAD.pose();
        Pose falcon = SHOOT_TOP_FALCON.pose();
        Pose prep = FLOWER_TOP_PREP.pose();
        Pose flowerTop = FLOWER_TOP.pose();
        Pose shootBot = SHOOT_BOT.pose();
        Path loadToFalcon = Paths.curve(load, CTRL_LOAD_TO_TOP_1.pose(), CTRL_LOAD_TO_TOP_2.pose(), falcon)
                .linear(load, falcon);

        return sequential(
                preloadAndLoad(load),
                waitMs(500),
                follow(loadToFalcon),
                settleAndShoot(),

                driveTo(falcon, prep),
                flowerDown(),

                intake(),
                waitMs(FLOWER_DOWN_MS),
                followWithTimeout(line(prep, flowerTop), SHOOT_TOP_TO_FLOWER_TOP_TIMEOUT_MS_FALCON),
                waitMs(FLOWER_TOP_WAIT_MS),
                driveTo(flowerTop, prep),
                waitMs(300),
                flowerUp(),
                driveTo(prep, falcon),
                settleAndShoot(),

                collectMidAndShoot(falcon, CTRL_TOP_TO_PREP_MID.pose(),
                        driveTo(FLOWER_MID.pose(), shootBot)),
                follow(curve(shootBot, CTRL_BOT_TO_PARK.pose(), TWO_PARK_SIDE.pose())),
                stopAll()
        );
    }
}
