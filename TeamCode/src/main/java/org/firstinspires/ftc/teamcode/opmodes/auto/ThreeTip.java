package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "3tip", group = "main")
public class ThreeTip extends TipAutoBase {
    @Override
    public Command runAutoCommand() {
        Pose shootTop = SHOOT_TOP_AFTER_FLOWER.pose();
        Pose partner = THREE_PARTNER.pose();
        Pose shootBot = THREE_SHOOT_BOT.pose();
        Path topToPartner = Paths.curve(shootTop, THREE_CTRL_TOP_TO_PARTNER_1.pose(),
                THREE_CTRL_TOP_TO_PARTNER_2.pose(), partner).linear(shootTop, partner);

        return sequential(
                preloadAndCollectTop(THREE_CTRL_LOAD_TO_TOP_1.pose()),

                intake(),
                follow(topToPartner),
                waitMs(PARTNER_MS),
                driveTo(partner, shootBot),
                stopTransfer(),
                settleAndSelectRoute(shootBot),
                stopAll()
        );
    }

    protected Command settleAndSelectRoute(Pose shootBot) {
        return sequential(waitMs(SETTLE_MS), shootAndFinishFromBottom(shootBot));
    }

    protected Command shootAndFinishFromBottom(Pose shootBot) {
        return sequential(
                shoot(SHOOT_GATE_MS),
                midAndPark(shootBot, THREE_CTRL_BOT_TO_PREP_MID.pose(),
                        line(THREE_SHOOT_BOT_AFTER_MID.pose(), THREE_PRE_PARK.pose()), THREE_PARK.pose())
        );
    }

    protected Command midAndPark(Pose from, Pose controlToMid, Path toPrePark, Pose park) {
        return sequential(
                collectMidAndShoot(from, controlToMid, driveTo(FLOWER_MID.pose(), THREE_SHOOT_BOT_AFTER_MID.pose())),
                follow(toPrePark),
                driveTo(THREE_PRE_PARK.pose(), park)
        );
    }
}
