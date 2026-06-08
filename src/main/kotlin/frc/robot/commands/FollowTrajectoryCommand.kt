package frc.robot.commands

import frc.robot.subsystems.DriveSubsystem
import edu.wpi.first.math.controller.LTVUnicycleController
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.trajectory.Trajectory
import edu.wpi.first.math.trajectory.TrajectoryConfig
import edu.wpi.first.math.trajectory.TrajectoryGenerator
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.Command

/**
 * Week 4 autonomous: drive a smooth S-curve path across the 2D field,
 * with NO driver input, using odometry to know where we are.
 *
 * How it works each loop:
 *   1. Ask the trajectory "where should I be right now?" (the goal pose).
 *   2. Ask odometry "where am I actually?" (the current pose).
 *   3. The LTVUnicycleController compares the two and outputs chassis speeds
 *      that steer the robot back onto the path.
 *
 * This is the same pattern FRC teams use for autonomous routines.
 */
class FollowTrajectoryCommand(
    private val drive: DriveSubsystem
) : Command() {

    private val timer = Timer()
    // LTVUnicycleController replaced RamseteController in recent WPILib seasons.
    // The default constructor uses well-tested tolerances and a 20 ms timestep.
    private val controller = LTVUnicycleController(0.02)
    private lateinit var trajectory: Trajectory

    init {
        // Tell the scheduler this command needs the drivetrain.
        addRequirements(drive)
    }

    override fun initialize() {
        // Build a path: start at origin, curve out to (3, 1), end at (5, 0).
        val config = TrajectoryConfig(3.0, 2.0)  // max velocity, max accel
            .setKinematics(drive.getKinematics())

        trajectory = TrajectoryGenerator.generateTrajectory(
            Pose2d(0.0, 0.0, Rotation2d(0.0)),
            listOf(
                edu.wpi.first.math.geometry.Translation2d(3.0, 1.0)
            ),
            Pose2d(5.0, 0.0, Rotation2d(0.0)),
            config
        )

        timer.restart()
    }

    override fun execute() {
        val elapsed = timer.get()
        val goal = trajectory.sample(elapsed)            // where we SHOULD be
        val current = drive.getPose()                    // where we ARE

        // The controller figures out the chassis speeds to correct any error.
        val chassisSpeeds = controller.calculate(current, goal)

        // Turn chassis speeds into individual wheel speeds and apply them.
        val wheelSpeeds = drive.getKinematics().toWheelSpeeds(chassisSpeeds)
        drive.setWheelSpeeds(wheelSpeeds)
    }

    override fun isFinished(): Boolean {
        // Done when we've run for the full length of the planned path.
        return timer.hasElapsed(trajectory.totalTimeSeconds)
    }

    override fun end(interrupted: Boolean) {
        drive.stop()
    }
}
