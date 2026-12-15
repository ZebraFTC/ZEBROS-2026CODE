package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Zebros Auto V4 RED", group = "Zebros")
public class ZebrosAutoV4Red extends ZebrosAutoV4Base {
    @Override
    protected boolean isRed() {
        return true;
    }
}
