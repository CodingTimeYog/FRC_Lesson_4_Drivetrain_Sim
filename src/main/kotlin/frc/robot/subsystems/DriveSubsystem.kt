package frc.robot.subsystems

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds
import edu.wpi.first.wpilibj.RobotController
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim
import edu.wpi.first.wpilibj.simulation.EncoderSim
import edu.wpi.first.wpilibj.Encoder
import edu.wpi.first.wpilibj.smartdashboard.Field2d
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.math.VecBuilder

/**
 * Week 4: A differential (tank) drivetrain that runs entirely in simulation.
 *
 * Three jobs this class does:
 *   1. Drive the (virtual) motors when we tell it to.
 *   2. Run a physics simulation so the encoders report realistic numbers.
 *   3. Use odometry to track WHERE the robot is on the field (x, y, heading).
 *
 * NOTE ON KOTLIN: WPILib officially ships Java/C++/Python. Kotlin runs on the
 * JVM, so it calls every WPILib Java class directly with no wrapper. The only
 * things to remember are Kotlin syntax differences: `val`/`var` instead of
 * types-first declarations, no semicolons, and named constructor calls.
 */
class DriveSubsystem : SubsystemBase() {

    // --- Robot physical constants (tune these to your real robot later) ---
    companion object {
        const val TRACK_WIDTH_METERS = 0.56      // distance between left & right wheels
        const val WHEEL_RADIUS_METERS = 0.0762    // 3-inch wheels
        const val ENCODER_RESOLUTION = 4096       // ticks per revolution
        const val GEAR_RATIO = 8.0                // motor rotations per wheel rotation
    }

    // --- "Real" hardware objects (in sim, these are driven by the sim below) ---
    private val leftMotor = PWMSparkMax(0)
    private val rightMotor = PWMSparkMax(1)

    private val leftEncoder = Encoder(0, 1)
    private val rightEncoder = Encoder(2, 3)

    // Kinematics converts chassis speed <-> individual wheel speeds.
    private val kinematics = DifferentialDriveKinematics(TRACK_WIDTH_METERS)

    // Odometry: given encoder distances + heading, it estimates field position.
    private val odometry = DifferentialDriveOdometry(
        Rotation2d(),   // starting heading
        0.0, 0.0        // starting left/right distance
    )

    // --- Simulation-only objects ---
    private val driveSim = DifferentialDrivetrainSim(
        DCMotor.getNEO(2),          // 2 NEO motors per side
        GEAR_RATIO,
        7.5,                        // moment of inertia (kg m^2)
        60.0,                       // robot mass (kg)
        WHEEL_RADIUS_METERS,
        TRACK_WIDTH_METERS,
        VecBuilder.fill(0.001, 0.001, 0.001, 0.1, 0.1, 0.005, 0.005)
    )
    private val leftEncoderSim = EncoderSim(leftEncoder)
    private val rightEncoderSim = EncoderSim(rightEncoder)

    // Field2d draws the robot on the dashboard so we can SEE it move.
    private val field = Field2d()

    init {
        // Encoder reports meters of travel, not raw ticks.
        val distancePerPulse =
            (2 * Math.PI * WHEEL_RADIUS_METERS) / ENCODER_RESOLUTION
        leftEncoder.distancePerPulse = distancePerPulse
        rightEncoder.distancePerPulse = distancePerPulse

        SmartDashboard.putData("Field", field)
    }

    /**
     * Arcade-style command: forward speed + turn rate, each from -1.0 to 1.0.
     */
    fun arcadeDrive(forward: Double, rotation: Double) {
        leftMotor.set(forward + rotation)
        rightMotor.set(forward - rotation)
    }

    /** Direct wheel-speed control, used by autonomous path following. */
    fun setWheelSpeeds(speeds: DifferentialDriveWheelSpeeds) {
        // Convert m/s to the -1..1 the motors expect (simplified for the demo).
        val maxSpeed = 3.0
        leftMotor.set(speeds.leftMetersPerSecond / maxSpeed)
        rightMotor.set(speeds.rightMetersPerSecond / maxSpeed)
    }

    fun stop() = arcadeDrive(0.0, 0.0)

    /** The robot's best guess of its (x, y, heading) on the field. */
    fun getPose(): Pose2d = odometry.poseMeters

    fun getKinematics() = kinematics

    /** Runs ~50x per second. This is where odometry stays up to date. */
    override fun periodic() {
        odometry.update(
            driveSim.heading,
            leftEncoder.distance,
            rightEncoder.distance
        )
        field.robotPose = odometry.poseMeters
    }

    /** Runs ~50x per second, but ONLY in simulation. Advances the physics. */
    override fun simulationPeriodic() {
        // Feed the motor outputs (scaled by battery voltage) into the sim.
        driveSim.setInputs(
            leftMotor.get() * RobotController.getInputVoltage(),
            rightMotor.get() * RobotController.getInputVoltage()
        )
        driveSim.update(0.02)  // advance physics by 20 ms

        // Push the simulated results back into the encoder readings.
        leftEncoderSim.distance = driveSim.leftPositionMeters
        leftEncoderSim.rate = driveSim.leftVelocityMetersPerSecond
        rightEncoderSim.distance = driveSim.rightPositionMeters
        rightEncoderSim.rate = driveSim.rightVelocityMetersPerSecond
    }
}
