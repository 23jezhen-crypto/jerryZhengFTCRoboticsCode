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
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "JerryAuto", group = "Autonomous")
public class JerryAuto extends LinearOpMode {

    private Follower follower;
    private CRServo intakeServo;
    private CRServo Ball_L_servo;
    private CRServo Ball_R_servo;
    private DcMotor intakeMotor;
    private DcMotor shooterMotor;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose apple = poseFactory.of(56, 9, 270);
    private final Pose point1 = poseFactory.of(8.9907, 9.2575, -90);
    private final Pose point1Control1 = poseFactory.of(37.6028, 59.5867, 0);
    private final Pose path1Start = poseFactory.of(8.9907, 9.2575, -90);
    private final Pose path1 = poseFactory.of(61.4837, 133.1405, 90);
    private final Pose path1Control1 = poseFactory.of(17.4305, 79.5142, 0);
    private final Pose point3Start = poseFactory.of(61.4837, 133.1405, 90);
    private final Pose point3 = poseFactory.of(12.8031, 118.3001, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                //for shooting at start
                instant(() -> shooterMotor.setPower(0.5325)),
                waitMs(3000),
                instant(() -> intakeServo.setPower(-1)),
                waitMs(5000),
                instant(()-> intakeServo.setPower(0)),
                instant(() -> shooterMotor.setPower(0)),
                //goes to colect balls
                follow(follower, path1()),

                //goes to second shooting area
                follow(follower, path1_2()),

                //parking
                follow(follower, path3())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(apple);
        follower.update();
        intakeServo = hardwareMap.get(CRServo.class, "Intake_servo");
        shooterMotor = hardwareMap.get(DcMotor.class, "Shooter");
        intakeServo = hardwareMap.get(CRServo.class, "Intake_servo");
        Ball_L_servo = hardwareMap.get(CRServo.class, "Ball_L_servo");
        Ball_R_servo = hardwareMap.get(CRServo.class, "Ball_R_servo");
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
    }

    public Path path1() {
        return Paths.curve(apple, point1Control1, point1).linear(apple, point1);
    }

    public Path path1_2() {
        return Paths.curve(path1Start, path1Control1, path1).linear(path1Start, path1);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }
}
