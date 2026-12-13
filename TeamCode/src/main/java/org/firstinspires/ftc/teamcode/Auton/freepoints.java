package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static org.firstinspires.ftc.teamcode.pedro.FollowCommands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.pedro.FollowCommands.follow;
import static org.firstinspires.ftc.teamcode.pedro.FollowCommands.turnTo;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystems.Robot;

@Autonomous(name = "Far just shoot - 1 tip", group = "Autonomous")
public class freepoints extends LinearOpMode {

    private Follower follower;
    private Robot robot;

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);

    private final Pose start = poseFactory.of(56, 12, 270);
    private final Pose pose1 = poseFactory.of(56, 21, 270);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                parallel(
                        robot.spinUp(),
                        robot.release()
                ),
                waitMs(500),
                robot.shoot(),
                waitMs(3000),
                follow(follower,path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        follower.setPose(start);
        follower.update();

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
    public Path path1() { return Paths.line(start, pose1).constant(pose1); }
}
