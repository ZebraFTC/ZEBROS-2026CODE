package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Auto V3, BLUE side. Same as RED, but it strafes left instead of right. All the logic is in ZebrosAutoBase. */
@Autonomous(name = "Zebros Auto V3 BLUE", group = "Zebros")
public class ZebrosAutoBlue extends ZebrosAutoBase {
    @Override
    protected boolean isRed() {
        return false;
    }
}
