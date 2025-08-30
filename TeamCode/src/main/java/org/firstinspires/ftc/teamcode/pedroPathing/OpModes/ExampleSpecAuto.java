package org.firstinspires.ftc.teamcode.pedroPathing.OpModes;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.Tuning;

@Autonomous
public class ExampleSpecAuto extends OpMode {
    private Follower follower;
    private Timer pathTimer;

    private int pathState;

    private final Pose startPose = new Pose(134.4516129032258, 96.51612903225806, Math.toRadians(-90));
    private final Pose setup1Pose = new Pose(80, 120, Math.toRadians(0));
    private final Pose dropOff1Pose = new Pose(125, 120, Math.toRadians(0));
    private final Pose setup2Pose = new Pose(80, 127, Math.toRadians(0));
    private final Pose dropOff2Pose = new Pose(45, 128, Math.toRadians(0));

    private PathChain scorePreload, grabPickup1, grabPickup2, grabPickup3, scorePickup1, scorePickup2, scorePickup3, park;

    public void buildPaths() {
        scorePreload = follower.pathBuilder()
                .setGlobalDeceleration(2)
                .addPath(
                        // Line 1
                        new BezierLine(
                                new Pose(134.000, 95.000, Math.toRadians(-90)),
                                new Pose(134.000, 100, Math.toRadians(-90))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(-90))
                .addPath(
                        // Line 1
                        new BezierLine(
                                new Pose(134.000, 100, Math.toRadians(-90)),
                                new Pose(70, 112.5, Math.toRadians(180))
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(-90), Math.toRadians(180))
                .addPath(
                        // Line 2
                        new BezierLine(
                                new Pose(70, 112.5, Math.toRadians(180)),
                                new Pose(70, 122.5, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addPath(
                        // Line 3
                        new BezierLine(
                                new Pose(70, 122.5, Math.toRadians(180)),
                                new Pose(105, 122.5, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addPath(
                        // Line 4
                        new BezierLine(
                                new Pose(105, 122.5, Math.toRadians(180)),
                                new Pose(70, 122.5, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addPath(
                        // Line 5
                        new BezierLine(
                                new Pose(70, 122.5, Math.toRadians(180)),
                                new Pose(70, 132, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addPath(
                        // Line 6
                        new BezierLine(
                                new Pose(70, 132, Math.toRadians(180)),
                                new Pose(105, 132, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addPath(
                        // Line 7
                        new BezierLine(
                                new Pose(105, 132, Math.toRadians(180)),
                                new Pose(70, 132, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addPath(
                        // Line 8
                        new BezierLine(
                                new Pose(70, 132, Math.toRadians(180)),
                                new Pose(70, 140, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addPath(
                        // Line 9
                        new BezierLine(
                                new Pose(70, 140, Math.toRadians(180)),
                                new Pose(115, 140, Math.toRadians(180))
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                /*
                 * Following the first path and setting holdEnd to true.
                 * This allows the robot to hold its endpoint if the path being followed is a PathChain.
                 * Without this,
                 */
                follower.followPath(scorePreload, true);
                setPathState(1);
                break;
            case 1:
                /*
                 * There are many ways to check if your robot has reached its target pose.
                 * We will provide examples of all of them in this autonomous program.
                 * follower.atParametricEnd(): Checks if the t-value (path completion value) is past your pathEndTValueConstraint.
                 * follower.atPose(): Checks if the robot is at a certain pose (x, y, and heading) given error constraints for each.
                 * follower.getCurrentTValue(): Gets the t-value (path completion value).
                 * follower.isBusy(): Checks the robot's position and waits until the robot position is 1 inch away from its target.
                 */

                /* Checks the robot's position and waits until the robot position is 1 inch away from its target. */
                if (!follower.isBusy()) {
                    /*
                     * Open outtake claw
                     * This can be done with a method like "servo.setPosition(OUTTAKE_CLAW_OPEN)"
                     */
                    setPathState(2);
                }
                break;
            case 2:
                // Checks if the current path's t-value (path completion value) is greater than 0.95 (95% done)
                if (follower.getCurrentTValue() > 0.95) {
                    /* Level 1 Ascent */
                    // Set the state to a case we won't use or define, so it just stops running a new path
                    setPathState(-1);
                }
                break;
        }
    }

    @Override
    public void loop() {
        // Loop robot movement and odometry values
        follower.update();
        // Loop the finite-state machine
        autonomousPathUpdate();

        // Feedback to Driver Hub
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }

    /**
     * This method is called once at the init of the OpMode.
     **/
    @Override
    public void init() {
        pathTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        buildPaths();
    }

    /**
     * This method is called once at the start of the OpMode. It runs all the setup actions, including building paths and starting the path system
     **/
    @Override
    public void start() {
        setPathState(0);
    }
}