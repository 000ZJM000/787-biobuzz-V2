package org.firstinspires.ftc.teamcode.v2.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff.Alliance;

/**
 * Route-only Autonomous executing PP/AutoRed1rudongdown.pp.json with full Pinpoint + IMU handoff.
 */
@Autonomous(
        name = "AutoRed1rudongdown",
        group = "787C V2",
        preselectTeleOp = BioBuzzV2TeleOp.OPMODE_NAME
)
public final class AutoRed1rudongdown extends RouteOnlyPedroAuto {
    public AutoRed1rudongdown() {
        super("AutoRed1rudongdown.pp.json", "AutoRed1rudongdown", Alliance.RED);
    }
}
