package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE side. Same paths as RED with strafe and turn flipped. All the logic is in ZebrosAutoBase. */
@Autonomous(name = "Zebros Auto BLUE", group = "Zebros")
public class ZebrosAutoBlue extends ZebrosAutoBase {
    @Override
    protected boolean isRed() {
        return false;
    }
}
