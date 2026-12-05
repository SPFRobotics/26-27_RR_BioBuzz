package org.firstinspires.ftc.teamcode.Auton;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;

final class AutoSequences {
    private AutoSequences() { }

    static Command step(String name, Consumer<String> setStage, Runnable action) {
        return instant(() -> {
            setStage.accept(name);
            action.run();
        });
    }

    static Command followToEnd(Follower follower, Path path) {
        return follow(follower, path).setDone(() -> !follower.isBusy());
    }

    static Command followWithFirstFlowerDrop(Follower follower, Path path, Runnable lowerRamp) {
        return parallel(
                followToEnd(follower, path),
                sequential(
                        waitUntil(() -> follower.parametricCompletion() >= 0.5 || !follower.isBusy()),
                        instant(lowerRamp)
                )
        );
    }

    static Command followWithRampUpWindow(
            Follower follower,
            Path path,
            double raiseT,
            double lowerT,
            Runnable raiseRamp,
            Runnable lowerRamp
    ) {
        return followWithRampUpWindow(
                follower,
                path,
                () -> raiseT,
                () -> lowerT,
                raiseRamp,
                lowerRamp
        );
    }

    static Command followWithRampUpWindow(
            Follower follower,
            Path path,
            DoubleSupplier raiseTSupplier,
            DoubleSupplier lowerTSupplier,
            Runnable raiseRamp,
            Runnable lowerRamp
    ) {
        return withRampUpWindow(
                followToEnd(follower, path),
                follower::parametricCompletion,
                follower::isBusy,
                raiseTSupplier,
                lowerTSupplier,
                raiseRamp,
                lowerRamp
        );
    }

    static Command withRampUpWindow(
            Command followPath,
            DoubleSupplier parametricCompletion,
            BooleanSupplier isBusy,
            double raiseT,
            double lowerT,
            Runnable raiseRamp,
            Runnable lowerRamp
    ) {
        return withRampUpWindow(
                followPath,
                parametricCompletion,
                isBusy,
                () -> raiseT,
                () -> lowerT,
                raiseRamp,
                lowerRamp
        );
    }

    static Command withRampUpWindow(
            Command followPath,
            DoubleSupplier parametricCompletion,
            BooleanSupplier isBusy,
            DoubleSupplier raiseTSupplier,
            DoubleSupplier lowerTSupplier,
            Runnable raiseRamp,
            Runnable lowerRamp
    ) {
        boolean[] raised = {false};
        boolean[] lowered = {false};

        Command rampWatcher = Command.build()
                .setStart(() -> {
                    raised[0] = false;
                    lowered[0] = false;
                })
                .setExecute(() -> {
                    double t = parametricCompletion.getAsDouble();
                    boolean busy = isBusy.getAsBoolean();
                    double raiseT = raiseTSupplier.getAsDouble();
                    double lowerT = lowerTSupplier.getAsDouble();
                    if (!raised[0] && busy && t >= raiseT && t < lowerT) {
                        raised[0] = true;
                        raiseRamp.run();
                    }
                    if (!lowered[0] && (t >= lowerT || !busy)) {
                        lowered[0] = true;
                        lowerRamp.run();
                    }
                })
                .setDone(() -> lowered[0]);

        return parallel(followPath, rampWatcher);
    }

    static Command shoot(
            String name,
            double feedMs,
            double spinupTimeoutMs,
            boolean lowerFlowerMech,
            double rampLowerDelayMs,
            Consumer<String> setStage,
            Runnable startFlywheels,
            BooleanSupplier isAtSpeed,
            Runnable startFeed,
            Runnable stopShooting,
            Runnable lowerRamp
    ) {
        double safeFeedMs = Math.max(0.0, feedMs);
        double safeTimeoutMs = Math.max(0.0, spinupTimeoutMs);
        Command feedPhase;
        if (!lowerFlowerMech) {
            feedPhase = waitMs(safeFeedMs);
        } else {
            double clampedDelay = Math.min(Math.max(0.0, rampLowerDelayMs), safeFeedMs);
            if (clampedDelay <= 0.0) {
                feedPhase = sequential(instant(lowerRamp), waitMs(safeFeedMs));
            } else {
                feedPhase = parallel(
                        waitMs(safeFeedMs),
                        sequential(waitMs(clampedDelay), instant(lowerRamp))
                );
            }
        }

        return sequential(
                instant(() -> {
                    setStage.accept(name + " - spin up");
                    startFlywheels.run();
                }),
                waitMs(safeTimeoutMs).until(isAtSpeed),
                instant(() -> {
                    setStage.accept(name + " - feed");
                    startFeed.run();
                }),
                feedPhase,
                instant(stopShooting)
        );
    }

    static Command returnToShootingSpot(Command followPath, double rampRaiseDelayMs, Runnable raiseRamp) {
        double safeDelayMs = Math.max(0.0, rampRaiseDelayMs);
        Command raiseCommand = safeDelayMs <= 0.0
                ? instant(raiseRamp)
                : sequential(waitMs(safeDelayMs), instant(raiseRamp));
        return parallel(followPath, raiseCommand);
    }

    static Command intakeAtFlower(
            String flower,
            Follower follower,
            Intake intake,
            Consumer<String> setStage,
            DoubleSupplier intakeMsSupplier,
            DoubleSupplier strafeInchesSupplier,
            DoubleSupplier strafePowerSupplier,
            Telemetry telemetry
    ) {
        ElapsedTime timer = new ElapsedTime();
        Pose[] center = new Pose[1];
        int[] direction = {1};

        return Command.build()
                .setStart(() -> {
                    setStage.accept("Intake " + flower + " - strafe");
                    intake.intake();
                    // Measure the offset from where we actually arrived at the flower.
                    center[0] = follower.pose();
                    direction[0] = 1;
                    timer.reset();
                    double limit = Math.abs(strafeInchesSupplier.getAsDouble());
                    if (limit == 0.0) {
                        follower.stop();
                    } else {
                        follower.manual(0, Range.clip(Math.abs(strafePowerSupplier.getAsDouble()), 0, 1), 0);
                    }
                })
                .setExecute(() -> {
                    Pose pose = follower.pose();
                    double heading = center[0].heading();
                    double offset = -(pose.x() - center[0].x()) * Math.sin(heading)
                            + (pose.y() - center[0].y()) * Math.cos(heading);
                    double limit = Math.abs(strafeInchesSupplier.getAsDouble());
                    if (offset >= limit) {
                        direction[0] = -1;
                    } else if (offset <= -limit) {
                        direction[0] = 1;
                    }
                    double headingError = Math.atan2(Math.sin(heading - pose.heading()),
                            Math.cos(heading - pose.heading()));
                    double turn = Range.clip(headingError * 2.0, -0.2, 0.2);
                    double power = Range.clip(Math.abs(strafePowerSupplier.getAsDouble()), 0, 1);
                    if (timer.milliseconds() >= intakeMsSupplier.getAsDouble() || limit == 0.0) {
                        follower.stop();
                    } else {
                        follower.manual(0, direction[0] * power, turn);
                    }
                    telemetry.addData("Flower strafe offset (in)", offset);
                    telemetry.addData("Flower strafe direction", direction[0]);
                    telemetry.addData("Flower intake elapsed (ms)", timer.milliseconds());
                })
                .setDone(() -> timer.milliseconds() >= intakeMsSupplier.getAsDouble())
                .setEnd(condition -> follower.stop());
    }
}
