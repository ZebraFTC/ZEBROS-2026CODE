package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Auto V2, RED side. All the logic and tuning is in ZebrosAutoBase. */
@Autonomous(name = "Zebros Auto V2 RED", group = "Zebros")
public class ZebrosAutoRed extends ZebrosAutoBase {
    @Override
    protected boolean isRed() {
        return true;
    }
}
