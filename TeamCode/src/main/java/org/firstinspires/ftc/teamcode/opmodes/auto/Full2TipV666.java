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

import org.firstinspires.ftc.teamcode.opmodes.AutoCommandBase;
//先吸角落预置，再吸两个flower
@Autonomous(name = "Full2TipV666", group = "main")
@Configurable
public class Full2TipV666 extends AutoCommandBase {

    /** 开局 shooter 加速多久再开门（毫秒）。 */
    public static double SPIN_UP_MS = 1700;
    /** 开局预装球开门时间（毫秒）。 */
    public static double PRELOAD_GATE_MS = 1300;
    /** 装填区停留时间（毫秒）。 */
    public static double LOAD_BOT_MS = 600;
    /** 上方一排吸球停留时间（毫秒）。 */
    public static double FLOWER_TOP_MS = 1000;
    /** flower 伸出后等多久再往前开（毫秒）。 */
    public static double FLOWER_DOWN_MS = 400;
    /** 中间一排吸球停留时间（毫秒）。 */
    public static double FLOWER_MID_MS = 400;
    /** 到射球点后稳定多久再开门（毫秒）。 */
    public static double SETTLE_MS = 300;
    /** 每次到 SHOOT_TOP 的开门时间（毫秒）。 */
    public static double SHOOT_GATE_MS = 1400;

    @Override
    public Pose getStartPose() {
        return START_BOT_STRAFE.pose();
    }

    @Override
    public Command runAutoCommand() {
        return sequential(
                startAuto(),
                waitMs(SPIN_UP_MS),
                shoot(PRELOAD_GATE_MS),
                intake(),

                // 下方
                follow(startToPrepbot2()),
                follow(prepbot2ToLoadbot2()),
                waitMs(LOAD_BOT_MS),
                follow(loadbot2ToShoottop2()),
                stopTransfer(),
                waitMs(SETTLE_MS),
                shoot(SHOOT_GATE_MS),
                intake(),

                // 上方一排
                flowerDown(),
                follow(shoottop2ToFlowertop()),
                follow(FlowertopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),
                follow(FlowertopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),
                follow(FlowertopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),
                waitMs(FLOWER_TOP_MS),

                follow(flowertopToShoottop2()),
                flowerUp(),

                stopTransfer(),
                waitMs(SETTLE_MS),
                shoot(SHOOT_GATE_MS),

                // 中间一排
                follow(shoottop2ToPrepmid()),
                intake(),
                flowerDown(),
                waitMs(FLOWER_DOWN_MS),
                follow(prepmidToFlowermid()),
                follow(flowermidToFlowermidshake()),
                follow(flowermidshakeToFlowermid()),
                follow(flowermidToFlowermidshake()),
                follow(flowermidshakeToFlowermid()),
                follow(flowermidToFlowermidshake()),
                follow(flowermidshakeToFlowermid()),
                waitMs(FLOWER_MID_MS),
                follow(flowermidToShoottop2()),
                flowerUp(),

                stopTransfer(),
                waitMs(SETTLE_MS),
                shoot(SHOOT_GATE_MS),

                follow(shoottop2ToPark()),
                stopAll()
        );
    }



    /** 射球点：直接用 Full2Tip 的 SHOOT_TOP。 */
    private Pose shootTop() {
        return SHOOT_TOP.pose();
    }


    public Path startToPrepbot2() {
        Pose a = START_BOT_STRAFE.pose(), b = PREP_BOT_2.pose();
        return Paths.line(a, b).linear(a, b);
    }

    public Path prepbot2ToLoadbot2() {
        Pose a = PREP_BOT_2.pose(), b = LOAD_BOT_2.pose();
        return Paths.line(a, b).linear(a, b);
    }

    public Path loadbot2ToShoottop2() {
        Pose a = LOAD_BOT_2.pose(), b = shootTop();
        return Paths.curve(a, CTRL_LOAD_BOT_2_TO_SHOOT_TOP_2.pose(), b).linear(a, b);
    }

    public Path shoottop2ToFlowertop() {
        Pose a = shootTop(), b = FLOWER_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path FlowertopToFlowertopshake() {
        Pose a = FLOWER_TOP.pose(), b = FLOWER_TOP_SHAKE.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path FlowertopshakeToFlowertop() {
        Pose a = FLOWER_TOP_SHAKE.pose(), b = FLOWER_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }


    public Path flowertopToShoottop2() {
        Pose a = FLOWER_TOP.pose(), b = shootTop();
        return Paths.line(a, b).linear(a, b);
    }

    public Path shoottop2ToPrepmid() {
        Pose a = shootTop(), b = PREP_MID.pose();
        return Paths.curve(a, CTRL_SHOOT_TOP_2_TO_PREP_MID.pose(), b).linear(a, b);
    }

    public Path prepmidToFlowermid() {
        Pose a = PREP_MID.pose(), b = FLOWER_MID.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path flowermidToFlowermidshake() {
        Pose a = FLOWER_MID.pose(), b = FLOWER_MID_SHAKE.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path flowermidshakeToFlowermid() {
        Pose a = FLOWER_MID_SHAKE.pose(), b = FLOWER_MID.pose();
        return Paths.line(a, b).linear(a, b);
    }

    public Path flowermidToShoottop2() {
        Pose a = FLOWER_MID.pose(), b = shootTop();
        return Paths.curve(a, CTRL_FLOWER_MID_TO_SHOOT_TOP_2.pose(), b).linear(a, b);
    }

    public Path shoottop2ToPark() {
        Pose a = shootTop(), b = PARK_V666.pose();
        return Paths.line(a, b).linear(a, b);
    }
}
