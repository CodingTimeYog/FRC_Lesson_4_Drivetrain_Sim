package frc.robot

import edu.wpi.first.wpilibj.TimedRobot
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.CommandScheduler

/**
 * The main Robot class. WPILib calls these methods automatically at the right
 * times: when the robot turns on, when autonomous starts, when teleop starts, etc.
 *
 * This is a "command-based" robot, so almost all the real work happens in the
 * CommandScheduler — we just call its run() method every loop.
 */
class Robot : TimedRobot() {

    private val robotContainer = RobotContainer()
    private var autonomousCommand: Command? = null

    /** Runs once when the robot code first starts. */
    override fun robotInit() {
        // RobotContainer wires everything up in its constructor, so nothing needed here.
    }

    /** Runs ~50 times per second, in EVERY mode. This drives the whole command system. */
    override fun robotPeriodic() {
        CommandScheduler.getInstance().run()
    }

    /** Runs once when autonomous mode begins. */
    override fun autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand()
        autonomousCommand?.schedule()
    }

    /** Runs once when teleop (driver control) begins. */
    override fun teleopInit() {
        // Cancel the autonomous command so it stops fighting the driver.
        autonomousCommand?.cancel()
    }

    /** Runs ~50 times per second, but ONLY in simulation. */
    override fun simulationPeriodic() {
        // Subsystem simulationPeriodic() methods are called automatically
        // by the scheduler, so there's nothing to add here.
    }
}