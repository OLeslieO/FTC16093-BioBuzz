package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.AutoCommandBase;
//最后吸角落预置
@Autonomous(name = "Full2Tip", group = "main")
@Configurable
public class Full2Tip extends AutoCommandBase {

    /** 开局 shooter 加速多久再开门（毫秒）。 */
    public static double SPIN_UP_MS = 800;
    /** 开局预装球开门时间（毫秒）。 */
    public static double PRELOAD_GATE_MS = 1500;
    /** flower 伸出后等多久再往前开（毫秒）。 */
    public static double FLOWER_DOWN_MS = 400;
    /** 中间一排吸球停留时间（毫秒）。 */
    public static double FLOWER_MID_MS = 500;
    /** 上方一排吸球停留时间（毫秒）。 */
    public static double FLOWER_TOP_MS = 500;
    /** 装填区停留时间（毫秒）。 */
    public static double LOAD_BOT_MS = 700;
    /** PREP_BOT → LOAD_BOT 这段路径最长跑多久（毫秒），超时直接截止。 */
    public static double PREPBOT_TO_LOADBOT_TIMEOUT_MS = 2500;
    /** 到射球点后稳定多久再开门（毫秒）。 */
    public static double SETTLE_MS = 300;
    /** 第一次到 SHOOT_TOP 的开门时间（毫秒）。 */
    public static double SHOOT_TOP_GATE_MS = 1500;
    /** 第二次到 SHOOT_TOP_2 的开门时间（毫秒）。 */
    public static double SHOOT_TOP_2_GATE_MS = 1300;

    @Override
    public Pose getStartPose() {
        return START_BOT_VER.pose();
    }

    @Override
    public Command runAutoCommand() {
        return sequential(
                // 开局：自动瞄准 + shooter 加速 + transfer 一直转，原地射预装球
                startAuto(),
                waitMs(SPIN_UP_MS),
                shoot(PRELOAD_GATE_MS),

                intake(),

                // 中间一排
                follow(startToPrepmid()),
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
                follow(flowermidToPrepmid()),
                flowerUp(),
                follow(prepmidToShoottop()),
                stopTransfer(),
                waitMs(SETTLE_MS),
                shoot(SHOOT_TOP_GATE_MS),

                intake(),

                // 上方一排（射球点 SHOOT_TOP 即上方吸球准备点，直接往前吸）
                flowerDown(),
                waitMs(FLOWER_DOWN_MS),
                follow(preptopToFlowertop()),
                follow(preptopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),
                follow(preptopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),
                follow(preptopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),



                waitMs(FLOWER_TOP_MS),
                follow(FlowertopToShoottop()),
                shoot(1000),
                flowerUp(),
                intake(),

                // 下方装填区
                follow(shoottopToPrepbot()),
                // 超过 PREPBOT_TO_LOADBOT_TIMEOUT_MS 没走完就直接进下一步
                follow(prepbotToLoadbot()).raceWith(waitMs(PREPBOT_TO_LOADBOT_TIMEOUT_MS)),
                waitMs(LOAD_BOT_MS),
                follow(loadbotToShoottop()),
                stopTransfer(),
                waitMs(SETTLE_MS),
                shoot(SHOOT_TOP_2_GATE_MS),

                // 停车
                follow(shoottopToPark()),
                stopAll()
        );
    }

    // ================= 路径 =================

    public Path startToPrepmid() {
        Pose a = START_BOT_VER.pose(), b = PREP_MID.pose();
        return Paths.line(a, b).linear(a, b);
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

    public Path flowermidToPrepmid() {
        Pose a = FLOWER_MID.pose(), b = PREP_MID_2.pose();
        return Paths.line(a, b).linear(a, b);
    }

    public Path prepmidToShoottop() {
        Pose a = PREP_MID_2.pose(), b = SHOOT_TOP.pose();
        return Paths.curve(a, CTRL_PREP_MID_TO_SHOOT_TOP.pose(), b).linear(a, b);
    }

    public Path preptopToFlowertop() {
        Pose a = SHOOT_TOP.pose(), b = FLOWER_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path preptopToFlowertopshake() {
        Pose a = FLOWER_TOP.pose(), b = FLOWER_TOP_SHAKE.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path FlowertopshakeToFlowertop() {
        Pose a = FLOWER_TOP_SHAKE.pose(), b = FLOWER_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path FlowertopToShoottop() {
        Pose a = FLOWER_TOP.pose(), b = SHOOT_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }



    public Path shoottopToPrepbot() {
    Pose a = SHOOT_TOP.pose(), b = PREP_BOT.pose();
        // 前 15% 保持 90°，之后从 90° 转到 -90°
    Pose hold = SHOOT_TOP.pose(75), turnEnd = PREP_BOT.pose(-90);
        return Paths.curve(a, CTRL_FLOWERTOP_PREPBOT_1.pose(), CTRL_FLOWERTOP_PREPBOT_2.pose(), b)
                .heading(Interpolator.piecewise()
                        .until(FLOWERTOP_PREPBOT_HOLD_T, Interpolator.linear(hold, hold))
                        .until(1, Interpolator.linear(hold, turnEnd)));
    }

    public Path prepbotToLoadbot() {
        Pose a = PREP_BOT.pose(), b = LOAD_BOT.pose();
        return Paths.line(a, b).tangent();
    }

    public Path loadbotToShoottop() {
        Pose a = LOAD_BOT.pose(), b = SHOOT_TOP_2.pose();
        return Paths.curve(a,CTRL_LOAD_SHOOT.pose(),CTRL_FLOWERTOP_PREPBOT_1.pose(), b).linear(a, b);
    }

    public Path shoottopToPark() {
        Pose a = SHOOT_TOP_2.pose(), b = PARK.pose();
        return Paths.line(a, b).linear(a, b);
    }
}
