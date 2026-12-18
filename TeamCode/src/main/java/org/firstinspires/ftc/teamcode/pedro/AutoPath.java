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
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous(name = "AutoPath")
public class AutoPath extends LinearOpMode {

    private Follower follower;
    private DcMotorEx shooterMotor;

    private CRServo intakeServo;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose apple = poseFactory.of(56, 9, -90);
    private final Pose path1 = poseFactory.of(10.5633, 92.9917, 0);
    private final Pose path1Control1 = poseFactory.of(16.8429, 25.5092, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                //Shoots
                instant(() -> shooterMotor.setVelocity(1450)),
                waitMs(3000),
                instant(() -> intakeServo.setPower(-1)),
                waitMs(5000),
                instant(()-> intakeServo.setPower(0)),
                instant(() -> shooterMotor.setVelocity(0)),
                //Parks
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(apple);
        follower.update();
        intakeServo = hardwareMap.get(CRServo.class, "Intake_servo");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");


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
        return Paths.curve(apple, path1Control1, path1).linear(apple, path1);
    }
}

