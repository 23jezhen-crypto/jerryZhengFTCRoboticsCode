package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="JerryTeleOp")
public class JerryTeleOp extends OpMode {
    DcMotor intakeMotor;
    DcMotor shooterMotor;
    DcMotor frontLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backLeftMotor;
    DcMotor backRightMotor;

    CRServo intakeServo;
    CRServo Ball_L_servo;
    CRServo Ball_R_servo;

    // JOSHS CODE
    private final SlewRateLimiter driveLimiter = new SlewRateLimiter(6.0);
    private final SlewRateLimiter strafeLimiter = new SlewRateLimiter(6.0);
    private final SlewRateLimiter rotateLimiter = new SlewRateLimiter(6.0);

    @Override
    public void init(){


        intakeMotor = hardwareMap.get(DcMotor.class, "Intake");
        shooterMotor = hardwareMap.get(DcMotor.class, "Shooter");

        frontLeftMotor = hardwareMap.get(DcMotor.class,"frontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotor.class,"frontRightMotor");
        backLeftMotor = hardwareMap.get(DcMotor.class,"backLeftMotor");
        backRightMotor = hardwareMap.get(DcMotor.class,"backRightMotor");
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeServo = hardwareMap.get(CRServo.class, "Intake_servo");
        Ball_L_servo = hardwareMap.get(CRServo.class, "Ball_L_servo");
        Ball_R_servo = hardwareMap.get(CRServo.class, "Ball_R_servo");

        // JOSHS CODE (delete comments when encoders are on and ready)

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    }

    @Override
    public void loop(){

        if (gamepad2.a){
            intakeMotor.setPower(1);
            Ball_L_servo.setPower(1);
            Ball_R_servo.setPower(1);
        }else {
            intakeMotor.setPower(0);
            Ball_L_servo.setPower(0);
            Ball_R_servo.setPower(0);
        }
        if (gamepad2.y){
            intakeMotor.setPower(-1);
            Ball_L_servo.setPower(-1);
            Ball_R_servo.setPower(-1);
        }else {
            intakeMotor.setPower(0);
            Ball_L_servo.setPower(0);
            Ball_R_servo.setPower(0);
        }

        intakeServo.setPower(gamepad2.right_stick_x);

        if (gamepad2.right_trigger == 1.0){
            shooterMotor.setPower(0.5325);
        }

        if (gamepad2.left_trigger == 1.0) {
            shooterMotor.setPower(0);
        }

        double y =0;
        double rx=0;
        double x =0;

        y=gamepad1.left_stick_y;
        rx= gamepad1.right_stick_x;
        x= gamepad1.left_stick_x * 1.1;

        // JOSHS CODE

        double filteredY = driveLimiter.calculate(y);
        double filteredX = strafeLimiter.calculate(x);
        double filteredRx = rotateLimiter.calculate(rx);


        double frontLeftPower = 0;
        double frontRightPower = 0;
        double backLeftPower = 0;
        double backRightPower = 0;


        frontLeftPower =   filteredY-filteredX-filteredRx;
        frontRightPower = -filteredY-filteredX-filteredRx;
        backLeftPower =   -filteredY-filteredX+filteredRx;
        backRightPower =  filteredY-filteredX+filteredRx;

    /*
    frontLeftPower =   y-x-rx;
    frontRightPower = -y-x-rx;
    backLeftPower =    y-x+rx;
    backRightPower =  -y-x+rx;
    */

        frontLeftMotor.setPower(frontLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backLeftMotor.setPower(backLeftPower);
        backRightMotor.setPower(backRightPower);

    }

    // JOSHS CODE
    private static class SlewRateLimiter {
        private final double rateLimit;
        private double prevValue;
        private final ElapsedTime timer;
        private double prevTime;

        public SlewRateLimiter(double limit) {
            rateLimit = limit;
            prevValue = 0;
            prevTime = 0;
            timer = new ElapsedTime();
        }

        public double calculate(double inputValue) {
            double currentTime = timer.seconds();
            double elapsedTime = currentTime - prevTime;
            double change = inputValue - prevValue;
            double maxChange = rateLimit * elapsedTime;

            prevValue += Math.max(-maxChange, Math.min(maxChange, change));
            prevTime = currentTime;
            return prevValue;


        }
    }
}








