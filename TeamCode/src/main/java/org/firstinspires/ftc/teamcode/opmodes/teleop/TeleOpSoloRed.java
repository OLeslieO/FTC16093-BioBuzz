package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** 固定红方：起点镜像、瞄准点、Limelight pipeline 和 tag 过滤（30-37）都跟随联盟。 */
@TeleOp(name = "TeleOp Solo Red", group = "main")
public class TeleOpSoloRed extends TeleOpSolo {
    @Override
    protected Alliance fixedAlliance() {
        return Alliance.RED;
    }
}
