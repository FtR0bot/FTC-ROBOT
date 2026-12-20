package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Pedro Auto Test", group = "Pedro")
@Disabled
public class AutoPedroTest extends OpMode {

    private Follower follower;
    private final ElapsedTime waitTimer = new ElapsedTime();
    private int state = 0;

    // Pozitiile sunt in inch, heading in radiani. Pune-le conform locului unde pui robotul.
    private final Pose startPose = new Pose(9, 9, Math.toRadians(90));
    private final Pose scorePose = new Pose(9, 33, Math.toRadians(90));   // 24 inch inainte
    private final Pose parkPose  = new Pose(33, 33, Math.toRadians(90));  // 24 inch lateral

    private Path startToScore() {
        return line(startPose, scorePose).linear(startPose, scorePose);
    }

    private Path scoreToPark() {
        return line(scorePose, parkPose).linear(scorePose, parkPose);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
    }

    @Override
    public void start() {
        follower.follow(startToScore());
        state = 1;
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case 1: // merge spre scorePose
                if (!follower.isBusy()) {
                    waitTimer.reset();
                    state = 2;
                }
                break;

            case 2: // aici pui actiunile (lansare, intake etc.); acum doar asteapta 1 secunda
                if (waitTimer.seconds() > 1.0) {
                    follower.follow(scoreToPark());
                    state = 3;
                }
                break;

            case 3: // merge spre parkPose
                if (!follower.isBusy()) {
                    state = 4;
                }
                break;

            case 4: // gata
                break;
        }

        telemetry.addData("state", state);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading (grade)", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }
}