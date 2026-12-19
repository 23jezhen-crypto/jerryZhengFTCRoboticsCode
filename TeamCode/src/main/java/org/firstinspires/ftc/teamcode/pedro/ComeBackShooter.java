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
import static com.pedropathing.ivy.groups.Groups.parallel;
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

@Autonomous(name = "ComeBackShooter", group = "Autonomous")
public class ComeBackShooter extends LinearOpMode {

    private Follower follower;
    private CRServo intakeServo;
    private CRServo Ball_L_servo;
    private CRServo Ball_R_servo;
    private DcMotor intakeMotor;
    private DcMotorEx shooterMotor;
    private Camera camera;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(27.0145, 9.5605, 180);
    private final Pose path1Control1 = poseFactory.of(39.4144, 27.2228, 0);
    private final Pose point2Start = poseFactory.of(27.0145, 9.5605, 180);
    private final Pose point2 = poseFactory.of(8.028, 9.4776, 180);
    private final Pose point3Start = poseFactory.of(8.028, 9.4776, 180);
    private final Pose point3 = poseFactory.of(56.6329, 8.951, 270);
    private final Pose point3Control1 = poseFactory.of(30.6992, 19.7317, 0);
    private final Pose point4Start = poseFactory.of(56.6329, 8.951, 270);
    private final Pose point4 = poseFactory.of(60.391, 132.8594, 90);
    private final Pose point4Control1 = poseFactory.of(0, 34.9588, 0);
    private final Pose point4Control2 = poseFactory.of(3.3784, 105.0723, 0);
    private final Pose point4Control3 = poseFactory.of(52.2424, 103.4566, 0);
    private final Pose point5Start = poseFactory.of(60.391, 132.8594, 90);
    private final Pose point5 = poseFactory.of(12.8914, 91.0795, 0);
    private final Pose point5Control1 = poseFactory.of(47.0524, 100.2251, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4Control3, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(

                shoot,


                follow(follower, path1()),

                parallel(intakeOn,
                follow(follower, path2())),

                parallel(intakeOff,
                follow(follower, path3())),

                conditional(
                        ()->camera.apriltag(),
                        parallel(shoot,
                                follow(follower, path4()) ),

                        follow(follower, path4())
                ),
                follow(follower, path4()),
                conditional(
                        ()->camera.apriltag(),
                        parallel(shoot, follow(follower, path5())),
                        follow(follower, path5())
                        )
        );
    }
    Command shoot = sequential(
            instant(() -> shooterMotor.setVelocity(1450)),
            waitMs(2500),
            instant(() -> intakeServo.setPower(-1)),
            waitMs(4000),
            instant(()-> intakeServo.setPower(0)),
            instant(() -> shooterMotor.setPower(0))
    );
    Command intakeOn = sequential(
            instant(()->intakeMotor.setPower(1)),
            instant(()->Ball_L_servo.setPower(1)),
            instant(()->Ball_R_servo.setPower(1))
    );
    Command intakeOff = sequential(
            instant(()->intakeMotor.setPower(0)),
            instant(()->Ball_L_servo.setPower(0)),
            instant(()->Ball_R_servo.setPower(0))
            );

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        intakeServo = hardwareMap.get(CRServo.class, "Intake_servo");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");
        Ball_L_servo = hardwareMap.get(CRServo.class, "Ball_L_servo");
        Ball_R_servo = hardwareMap.get(CRServo.class, "Ball_R_servo");
        intakeMotor = hardwareMap.get(DcMotor.class, "Intake");
        waitForStart();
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
    }}

//    public Path path1() {
//        return Paths.curve(start, path1Control1, path1).linear(start, path1);
//    }
//
//    public Path path2() {
//        return Paths.line(point2Start, point2).linear(point2Start, point2);
//    }
//
//    public Path path3() {
//        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
//    }
//
//    public Path path4() {
//        return Paths.curve(point4Start, point4Control1, point4Control2, point4Control3, point4).linear(point4Start, point4);
//    }
//
//    public Path path5() {
//        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
//    }
//}
