package frc.robot

import edu.wpi.first.wpilibj.RobotBase

/**
 * Do NOT rename this file or the package. The build (ROBOT_MAIN_CLASS in
 * build.gradle) is hard-wired to frc.robot.Main, and WPILib won't start without it.
 *
 * All this does is hand control to the WPILib framework, telling it which
 * Robot class to run.
 */
object Main {
    @JvmStatic
    fun main(args: Array<String>) {
        RobotBase.startRobot { Robot() }
    }
}