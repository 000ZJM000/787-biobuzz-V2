package org.firstinspires.ftc.teamcode.v2.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff.Alliance;

/**
 * Route-only Autonomous executing PP/AutoRed1rudongup.pp.json with full Pinpoint + IMU handoff.
 */
@Autonomous(
        name = "AutoRed1rudongup",
        group = "787C V2",
        preselectTeleOp = BioBuzzV2TeleOp.OPMODE_NAME
)
public final class AutoRed1rudongup extends RouteOnlyPedroAuto {
    public AutoRed1rudongup() {
        super("AutoRed1rudongup.pp.json", "AutoRed1rudongup", Alliance.RED);
    }
}
