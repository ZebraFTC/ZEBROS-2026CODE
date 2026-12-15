package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Zebros Auto V4 BLUE", group = "Zebros")
public class ZebrosAutoV4Blue extends ZebrosAutoV4Base {
    @Override
    protected boolean isRed() {
        return false;
    }
}
