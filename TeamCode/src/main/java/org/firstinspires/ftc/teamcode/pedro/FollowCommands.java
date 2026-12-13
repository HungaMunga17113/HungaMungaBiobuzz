package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;

/**
 * Ivy commands for the Pedro 3.0 {@link Follower}. Ivy 1.0.0's own PedroCommands
 * targets the Pedro 2.x PathChain API, so these replace it.
 */
public final class FollowCommands {
    private FollowCommands() {}

    /** Follows the path and finishes when the follower is no longer busy. */
    public static CommandBuilder follow(Follower follower, Path path) {
        return new CommandBuilder()
                .requiring(follower)
                .setStart(() -> follower.follow(path))
                .setDone(() -> !follower.isBusy());
    }

    /** turn in place to pose, done within tol rad */
    public static CommandBuilder turnTo(Follower follower, Pose pose, double tol) {
        return new CommandBuilder()
                .requiring(follower)
                .setStart(() -> follower.hold(pose))
                .setDone(() -> Angle.smallestDifference(follower.pose().heading(), pose.heading()) < tol);
    }

    public static CommandBuilder turnTo(Follower follower, Pose pose) {
        return turnTo(follower, pose, Math.toRadians(2));
    }

    /**
     * Waits ms. Use this instead of Ivy's Commands.waitMs, which uses the Pedro 2.x
     * com.pedropathing.util.Timer (gone in 3.0) and crashes the whole RC app with NoClassDefFoundError.
     */
    public static CommandBuilder waitMs(double ms) {
        long[] startNs = {0};
        return new CommandBuilder()
                .setStart(() -> startNs[0] = System.nanoTime())
                .setDone(() -> (System.nanoTime() - startNs[0]) / 1e6 >= ms);
    }

    /** Holds the given pose until the command is interrupted or cancelled. */
    public static CommandBuilder hold(Follower follower, Pose pose) {
        return new CommandBuilder()
                .requiring(follower)
                .setStart(() -> follower.hold(pose))
                .setDone(() -> false);
    }
}
