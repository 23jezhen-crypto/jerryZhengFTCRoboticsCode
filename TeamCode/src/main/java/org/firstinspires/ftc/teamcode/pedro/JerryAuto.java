package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Camera;
// LIMELIGHT IMPORTS
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorEx;


@Autonomous(name = "JerryAuto")
public class JerryAuto extends LinearOpMode {

    private Follower follower;
    private CRServo intakeServo;
    private CRServo Ball_L_servo;
    private CRServo Ball_R_servo;
    private DcMotor intakeMotor;
    private DcMotorEx shooterMotor;
    private Camera camera;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose apple = poseFactory.of(56, 9, 270);
    private final Pose point1 = poseFactory.of(8.7389, 8.754, -90);
    private final Pose point1Control1 = poseFactory.of(37.6028, 59.5867, 0);
    private final Pose point2Start = poseFactory.of(8.7389, 8.754, -90);
    private final Pose point2 = poseFactory.of(23.7889, 105.3874, -90);
    private final Pose point2Control1 = poseFactory.of(33.3431, 60.1253, 0);
    private final Pose path3Start = poseFactory.of(23.7889, 105.3874, -90);
    private final Pose path3 = poseFactory.of(59.7695, 131.2537, 90);
    private final Pose path3Control1 = poseFactory.of(65.8048, 106.5412, 0);
    private final Pose point4Start = poseFactory.of(59.7695, 131.2537, 90);
    private final Pose point4 = poseFactory.of(14.174, 118.3001, 90);
    private final Pose point4Control1 = poseFactory.of(38.4351, 106.5412, 0);

    // Autonomous routine MAINZ
    public Command autoRoutine() {
        return sequential(

                //shoots
                instant(() -> shooterMotor.setVelocity(0.5325)),
                waitMs(2500),
                instant(() -> intakeServo.setPower(-1)),
                waitMs(4000),
                instant(()-> intakeServo.setPower(0)),
                instant(() -> shooterMotor.setPower(0)),

//                deadline(
//                        waitMs(5000), DEADLINES!!!!!
//                        follow(follower, path1())
//                ),

                //moves to get balls
                follow(follower, path1()),
                instant(()->intakeMotor.setPower(1)),
                instant(()->Ball_L_servo.setPower(1)),
                instant(()->Ball_R_servo.setPower(1)),
                waitMs(3000),

                //moves to next shooting spot
                follow(follower, path2()),
                follow(follower, path3()),

                conditional( // IF FUNCTION APRILTAG = TRUE THEN SHOOTS IF FALSE THEN PARKS
                        () -> camera.apriltag(),
                        shoot,
                        follow(follower, path4()),
                )
//                    // SHOOTS IF SEES APRILTAGS IF NOT JUST GOES PARK?
//                    instant(() -> shooterMotor.setVelocity(0.5325)),
//                    waitMs(2500),
//                    instant(() -> intakeServo.setPower(-1)),
//                    waitMs(4000),
//                    instant(()-> intakeServo.setPower(0)),
//                    instant(() -> shooterMotor.setPower(0)),
//                //parks
//                follow(follower, path4()),
//        );
    }
            Command shoot = sequential(
                    instant(() -> shooterMotor.setVelocity(0.5325)),
                    waitMs(2500),
                    instant(() -> intakeServo.setPower(-1)),
                    waitMs(4000),
                    instant(()-> intakeServo.setPower(0)),
                    instant(() -> shooterMotor.setPower(0)),
                    follow(follower, path4()),
                    );

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(apple);
        follower.update();
        intakeServo = hardwareMap.get(CRServo.class, "Intake_servo");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");
        Ball_L_servo = hardwareMap.get(CRServo.class, "Ball_L_servo");
        Ball_R_servo = hardwareMap.get(CRServo.class, "Ball_R_servo");
        intakeMotor = hardwareMap.get(DcMotor.class, "Intake");

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(apple, point1Control1, point1).linear(apple, point1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(path3Start, path3Control1, path3).linear(path3Start, path3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }
}

