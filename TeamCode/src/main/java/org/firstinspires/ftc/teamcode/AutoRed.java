package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "AutoRed", group = "Autonomous")
public class AutoRed extends LinearOpMode {
    public double MovePower;
    public double ShootSpeed;
    public DcMotorEx FrontLeft;
    public DcMotorEx FrontRight;
    public DcMotorEx BackLeft;
    public DcMotorEx BackRight;
    public Servo flap;
    public DcMotor intake;
    public DcMotor transfer;
    public DcMotorEx shooter;
    public Servo ramp;
    @Override
    public void runOpMode() {
        MovePower = .5;
        ShootSpeed = 0.25;
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        ramp = hardwareMap.get(Servo.class, "Ramp");
        flap = hardwareMap.get(Servo.class, "Flap");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        FrontLeft = hardwareMap.get(DcMotorEx.class, "FL");
        FrontRight = hardwareMap.get(DcMotorEx.class, "FR");
        BackLeft = hardwareMap.get(DcMotorEx.class, "BL");
        BackRight = hardwareMap.get(DcMotorEx.class, "BR");

        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        FrontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FrontRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BackLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BackRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        FrontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FrontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BackLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BackRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FrontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        BackLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        if (opModeIsActive()) {
            drive(100, 1, 1, 1, 1, false);
            drive(500, 1, -1, -1, 1, false);

            shootCycle();

//            FrontLeft.setPower(.3);
//            FrontRight.setPower(.3);
//            BackLeft.setPower(.3);
//            BackRight.setPower(.3);
//
//            sleep(1000);
//
//            FrontLeft.setPower(0);
//            FrontRight.setPower(0);
//            BackLeft.setPower(0);
//            BackRight.setPower(0);
        }
    }

    public void shootCycle() {
        shooter.setPower(0.5);
        sleep(1250);

        flap.setPosition(0);
        intake.setPower(1);
        transfer.setPower(1);
        sleep(4000);

        intake.setPower(0);
        transfer.setPower(0);
        shooter.setPower(0);
        flap.setPosition(0.3);
    };

    public void drive(int ticks, int FLTarget, int FRTarget, int BLTarget, int BRTarget, boolean intakeAndTransfer) {
        FrontLeft.setTargetPosition(FrontLeft.getCurrentPosition() + (ticks*FLTarget));
        FrontRight.setTargetPosition(FrontRight.getCurrentPosition() + (ticks*FRTarget));
        BackLeft.setTargetPosition(BackLeft.getCurrentPosition() + (ticks*BLTarget));
        BackRight.setTargetPosition(BackRight.getCurrentPosition() + (ticks*BRTarget));

        FrontLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        FrontRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        BackLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        BackRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);


        FrontLeft.setPower(MovePower);
        FrontRight.setPower(MovePower);
        BackLeft.setPower(MovePower);
        BackRight.setPower(MovePower);


        double timeout = getRuntime() + 5.0;

        while (opModeIsActive()
                && (FrontLeft.isBusy()
                || FrontRight.isBusy()
                || BackLeft.isBusy()
                || BackRight.isBusy())
                && getRuntime() < timeout) {

            if (intakeAndTransfer) {
                intake.setPower(1);
                transfer.setPower(1);
                flap.setPosition(0.3);
            }
        }
        stopRobot();
    }

    private void stopRobot() {
        FrontLeft.setPower(0);
        FrontRight.setPower(0);
        BackLeft.setPower(0);
        BackRight.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }
}

