package frc.robot

import edu.wpi.first.wpilibj.XboxController
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.RunCommand 
import frc.robot.commands.FollowTrajectoryCommand
import frc.robot.subsystems.DriveSubsystem
/**
 * RobotContainer is where we connect subsystems, controllers, and commands.
 * This is the standard WPILib "command-based" structure.
 */
class RobotContainer {

    private val drive = DriveSubsystem()
    private val controller = XboxController(0)

    init {
        // TELEOP: default command = drive with the joysticks.
        // Left stick Y = forward/back, right stick X = turn.
        drive.defaultCommand = RunCommand({
            drive.arcadeDrive(
                -controller.leftY,   // negate: pushing up should be positive
                -controller.rightX
            )
        }, drive)
    }

    /** AUTONOMOUS: the command the robot runs on its own at match start. */
    fun getAutonomousCommand(): Command {
        return FollowTrajectoryCommand(drive)
    }
}
