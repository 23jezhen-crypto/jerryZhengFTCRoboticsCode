package org.firstinspires.ftc.teamcode;

//IMPORTS
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
//  IMPORTS THE CAMERA MOD
import org.firstinspires.ftc.teamcode.subsystems.Camera;

@TeleOp(name="JerryTeleOp")
public class JerryTeleOp extends OpMode {
    // CLASS FOR CAMERA
    Camera camera;

    //SHOOTING SYSTEM DEFINING
    CRServo intakeServo;
    DcMotorEx shooterMotor;


    //DRIVE MOTORS DEFINING
    DcMotor frontLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backLeftMotor;
    DcMotor backRightMotor;


    //INTAKE SYSTEM DEFINING
    DcMotor intakeMotor;
    CRServo Ball_L_servo;
    CRServo Ball_R_servo;

    // SMOOTHING DRIVING VARIABLES
    private final SlewRateLimiter driveLimiter = new SlewRateLimiter(6.0);
    private final SlewRateLimiter strafeLimiter = new SlewRateLimiter(6.0);
    private final SlewRateLimiter rotateLimiter = new SlewRateLimiter(6.0);

    @Override
    public void init(){
        camera = new Camera(hardwareMap);

        //SHOOTING SYSTEM HARDWARE MAP
        intakeServo = hardwareMap.get(CRServo.class, "Intake_servo");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");

        //DRIVE MOTORS HARDWARE MAP
        frontLeftMotor = hardwareMap.get(DcMotor.class,"frontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotor.class,"frontRightMotor");
        backLeftMotor = hardwareMap.get(DcMotor.class,"backLeftMotor");
        backRightMotor = hardwareMap.get(DcMotor.class,"backRightMotor");
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //INTAKE SYSTEMS HARDWARE MAP
        intakeMotor = hardwareMap.get(DcMotor.class, "Intake");
        Ball_L_servo = hardwareMap.get(CRServo.class, "Ball_L_servo");
        Ball_R_servo = hardwareMap.get(CRServo.class, "Ball_R_servo");

        //ENCODERS HARDWARE MAP
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

    }

    @Override
    public void loop(){
        // CAMERA TELEMETRY
        telemetry.addData("apriltags", camera.apriltag());
        telemetry.addData("shootor motor", shooterMotor.getVelocity());
        telemetry.update();
        //INTAKE SYSTEM OLD
//        if (gamepad2.a){
//            intakeMotor.setPower(1);        //MAKES ALL INTAKE MOTORS AND SERVOS GO NORMAL DIRECTION (INTAKES BALLS)
//            Ball_L_servo.setPower(1);
//            Ball_R_servo.setPower(1);
//        }else {
//            intakeMotor.setPower(0);        //TURNS OFF ALL INTAKE MOTORS AND SERVOS
//            Ball_L_servo.setPower(0);
//            Ball_R_servo.setPower(0);
//        }
//        if (gamepad2.y){
//            intakeMotor.setPower(-1);       //MAKES ALL INTAKE MOTORS AND SERVOS GO BACKWARDS (FOR EJECTING EXTRA BALLS)
//            Ball_L_servo.setPower(-1);
//            Ball_R_servo.setPower(-1);
//        }else {
//            intakeMotor.setPower(0);        //TURNS OFF ALL INTAKE MOTORS AND SERVOS
//            Ball_L_servo.setPower(0);
//            Ball_R_servo.setPower(0);
//        }

        // INTAKE SYSTEM NEW
        intakeMotor.setPower(-gamepad2.left_stick_x);    // USES LEFT JOYSTICK ON GAMEPAD 2 TO CONTROL INTAKE AND OUT TAKE SYSTEM
        Ball_L_servo.setPower(-gamepad2.left_stick_x);
        Ball_R_servo.setPower(-gamepad2.left_stick_x);

        //INTAKE TO THE FLYWHEEL
        intakeServo.setPower(gamepad2.right_stick_x);       //USES THE RIGHT STICK ON CONTROLLER TO INTAKE (CAN GO FORWARDS AND REVERSE)

        //FLYWHEEL FOR SHOOTING
        if (gamepad2.right_trigger > 0.7) {     // TURNING ON THE FLYWHEEL
            shooterMotor.setVelocity(1000);
        }
        if (gamepad2.left_trigger > 0.7)  {     //TURNS OFF THE FLYWHEEL
            shooterMotor.setPower(0);
        }
//        if (gamepad2.right_bumper) {                //MAKES FLYWHEEL GO BACKWARD
//            shooterMotor.setPower(-0.05);
//        }

        double y =0;
        double rx=0;
        double x =0;

        y=  gamepad1.left_stick_y;
        rx= gamepad1.right_stick_x;
        x=  gamepad1.left_stick_x * 1.1;

        // JOSH'S CODE FOR SMOOTH ACCELERATION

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
    NORMAL DRIVING CODE - COMMENT OUT JOSHES CODE OUT IF USE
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

    // JOSH'S CODE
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








