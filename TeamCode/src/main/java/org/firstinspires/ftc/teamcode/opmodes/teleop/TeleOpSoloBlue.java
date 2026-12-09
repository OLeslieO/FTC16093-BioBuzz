package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** 固定蓝方：起点镜像、瞄准点、Limelight pipeline 和 tag 过滤（38-45）都跟随联盟。 */
@TeleOp(name = "TeleOp Solo Blue", group = "main")
public class TeleOpSoloBlue extends TeleOpSolo {
    @Override
    protected Alliance fixedAlliance() {
        return Alliance.BLUE;
    }
}
