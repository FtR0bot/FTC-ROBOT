package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Pedro Pathing Test", group = "Pedro")
public class PedroPathingTest extends OpMode {

    private Follower follower;
    private int state = 0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start  = poseFactory.of(56, 8, 90);
    private final Pose path1  = poseFactory.of(10.3494, 74.744, 90);
    private final Pose point2 = poseFactory.of(9.9696, 95.997, 90);

    private Path path1() {
        return line(start, path1).constant(path1);
    }

    private Path path2() {
        return line(path1, point2).constant(point2);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
    }

    @Override
    public void start() {
        follower.follow(path1());
        state = 1;
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case 1:
                if (!follower.isBusy()) {
                    follower.follow(path2());
                    state = 2;
                }
                break;
            case 2:
                if (!follower.isBusy()) {
                    state = 3;
                }
                break;
            case 3:
                break;
        }

        telemetry.addData("state", state);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading (grade)", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }
}