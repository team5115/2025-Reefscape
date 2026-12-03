package frc.team5115.subsystems.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.team5115.Constants.AutoConstants;
import frc.team5115.Constants.SwerveConstants;
import frc.team5115.util.LocalADStarAK;
import java.util.ArrayList;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drivetrain extends SubsystemBase {
    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
    private final Module[] modules = new Module[4]; // FL, FR, BL, BR
    private final SysIdRoutine sysId;
    private final SysIdRoutine spinSysId;
    private final Field2d field = new Field2d();

    // TODO tune drive pids
    private final double linear_kp = 1.9 * AutoConstants.MAX_AUTOALIGN_LINEAR_SPEED;
    private final double linear_ki = 0.125 * AutoConstants.MAX_AUTOALIGN_LINEAR_SPEED;
    private final double linear_kd = 0.5 * AutoConstants.MAX_AUTOALIGN_LINEAR_SPEED;
    private final double angular_kp = 0.5 * SwerveConstants.MAX_ANGULAR_SPEED;
    private final double angular_ki = 0.0 * SwerveConstants.MAX_ANGULAR_SPEED;
    private final double angular_kd = 0.0 * SwerveConstants.MAX_ANGULAR_SPEED;

    private final double linearPidTolerence = 0.04;

    private final ProfiledPIDController anglePid =
            new ProfiledPIDController(
                    angular_kp,
                    angular_ki,
                    angular_kd,
                    new TrapezoidProfile.Constraints(
                            SwerveConstants.MAX_ANGULAR_SPEED, SwerveConstants.MAX_ANGULAR_SPEED * 2));
    private final PIDController translationPid = new PIDController(linear_kp, linear_ki, linear_kd);

    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(SwerveConstants.MODULE_TRANSLATIONS);
    private Rotation2d rawGyroRotation = new Rotation2d();
    private SwerveModulePosition[] lastModulePositions = // For delta tracking
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            };
    private final SwerveDrivePoseEstimator poseEstimator =
            new SwerveDrivePoseEstimator(
                    kinematics,
                    rawGyroRotation,
                    lastModulePositions,
                    new Pose2d(),
                    VecBuilder.fill(0.1, 0.1, 0.1),
                    VecBuilder.fill(0.9, 0.9, 0.9));

    public Drivetrain(
            GyroIO gyroIO,
            ModuleIO flModuleIO,
            ModuleIO frModuleIO,
            ModuleIO blModuleIO,
            ModuleIO brModuleIO) {
        this.gyroIO = gyroIO;
        modules[0] = new Module(flModuleIO, 0);
        modules[1] = new Module(frModuleIO, 1);
        modules[2] = new Module(blModuleIO, 2);
        modules[3] = new Module(brModuleIO, 3);

        anglePid.enableContinuousInput(-Math.PI, Math.PI);
        translationPid.setTolerance(linearPidTolerence);
        translationPid.setIntegratorRange(
                -AutoConstants.MAX_AUTOALIGN_LINEAR_SPEED * 0.5,
                AutoConstants.MAX_AUTOALIGN_LINEAR_SPEED * 0.5);
        anglePid.setTolerance(Math.toRadians(4));

        AutoBuilder.configure(
                this::getPose,
                this::setPose,
                () -> getChassisSpeeds(),
                (var speeds, var feedforwards) -> runVelocity(speeds),
                new PPHolonomicDriveController(
                        new PIDConstants(linear_kp, linear_ki, linear_kd),
                        new PIDConstants(angular_kp, angular_ki, angular_kd)),
                SwerveConstants.getRobotConfig(),
                () -> isRedAlliance(),
                this);
        Pathfinding.setPathfinder(new LocalADStarAK());
        PathPlannerLogging.setLogActivePathCallback(
                (activePath) -> {
                    Logger.recordOutput(
                            "Odometry/Trajectory", activePath.toArray(new Pose2d[activePath.size()]));
                    field.getObject("traj").setPoses(activePath);
                });
        PathPlannerLogging.setLogTargetPoseCallback(
                (targetPose) -> {
                    Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
                });

        // Configure SysId
        sysId =
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                null,
                                null,
                                null,
                                (state) -> Logger.recordOutput("Drive/StraightSysIdState", state.toString())),
                        new SysIdRoutine.Mechanism(
                                (voltage) -> {
                                    Logger.recordOutput("Drive/SysIdVoltage", voltage);
                                    for (int i = 0; i < 4; i++) {
                                        modules[i].runCharacterization(voltage.baseUnitMagnitude());
                                    }
                                },
                                null,
                                this));

        // Configure spinning sysid to spin ccw
        final Rotation2d[] moduleRotations =
                new Rotation2d[] {
                    Rotation2d.fromDegrees(135), // front left
                    Rotation2d.fromDegrees(45), // front right
                    Rotation2d.fromDegrees(225), // back left
                    Rotation2d.fromDegrees(315) // back right
                };
        spinSysId =
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                null,
                                null,
                                null,
                                (state) -> Logger.recordOutput("Drive/SpinSysIdState", state.toString())),
                        new SysIdRoutine.Mechanism(
                                (voltage) -> {
                                    updateAngularLogging();
                                    Logger.recordOutput("Drive/SysIdVoltage", voltage);
                                    for (int i = 0; i < 4; i++) {
                                        modules[i].runCharacterization(voltage.baseUnitMagnitude(), moduleRotations[i]);
                                    }
                                },
                                null,
                                this));

        SmartDashboard.putData(
                "Swerve Drive",
                new Sendable() {
                    @Override
                    public void initSendable(SendableBuilder builder) {
                        builder.setSmartDashboardType("SwerveDrive");

                        builder.addDoubleProperty(
                                "Front Left Angle", () -> modules[0].getAngle().getRadians(), null);
                        builder.addDoubleProperty(
                                "Front Left Velocity", () -> modules[0].getVelocityMetersPerSec(), null);

                        builder.addDoubleProperty(
                                "Front Right Angle", () -> modules[1].getAngle().getRadians(), null);
                        builder.addDoubleProperty(
                                "Front Right Velocity", () -> modules[1].getVelocityMetersPerSec(), null);

                        builder.addDoubleProperty(
                                "Back Left Angle", () -> modules[2].getAngle().getRadians(), null);
                        builder.addDoubleProperty(
                                "Back Left Velocity", () -> modules[2].getVelocityMetersPerSec(), null);

                        builder.addDoubleProperty(
                                "Back Right Angle", () -> modules[3].getAngle().getRadians(), null);
                        builder.addDoubleProperty(
                                "Back Right Velocity", () -> modules[3].getVelocityMetersPerSec(), null);

                        builder.addDoubleProperty("Robot Angle", () -> getRotation().getRadians(), null);
                    }
                });

        SmartDashboard.putData(field);
    }

    Rotation2d previousRotation = null;
    Double previousFPGATime = null;

    public void resetAngularPreviousMeasures() {
        previousRotation = null;
        previousFPGATime = null;
    }

    private void updateAngularLogging() {
        if (previousFPGATime != null && previousRotation != null) {
            final double rotationDelta = getGyroRotation().minus(previousRotation).getRadians();
            final double timeDelta = Timer.getFPGATimestamp() - previousFPGATime;
            Logger.recordOutput("Drive/AngularVelocityRadPerSec", rotationDelta / timeDelta);
            Logger.recordOutput("Drive/RotationRadians", getGyroRotation().getRadians());
        }
        previousFPGATime = Timer.getFPGATimestamp();
        previousRotation = getGyroRotation();
    }

    public Command driveAllSysIds() {
        return Commands.sequence(
                sysIdQuasistatic(SysIdRoutine.Direction.kForward),
                resetBetweenSysIdRoutines(),
                sysIdQuasistatic(SysIdRoutine.Direction.kReverse),
                resetBetweenSysIdRoutines(),
                sysIdDynamic(SysIdRoutine.Direction.kForward),
                resetBetweenSysIdRoutines(),
                sysIdDynamic(SysIdRoutine.Direction.kReverse),
                resetBetweenSysIdRoutines(),
                sysIdSpinQuasistatic(SysIdRoutine.Direction.kForward),
                resetBetweenSysIdRoutines(),
                sysIdSpinQuasistatic(SysIdRoutine.Direction.kReverse),
                resetBetweenSysIdRoutines(),
                sysIdSpinDynamic(SysIdRoutine.Direction.kForward),
                resetBetweenSysIdRoutines(),
                sysIdSpinDynamic(SysIdRoutine.Direction.kReverse));
    }

    private Command resetBetweenSysIdRoutines() {
        return Commands.waitSeconds(1.5)
                .andThen(Commands.runOnce(this::resetAngularPreviousMeasures, this));
    }

    @Override
    public void periodic() {
        gyroIO.updateInputs(gyroInputs);
        Logger.processInputs("Drive/Gyro", gyroInputs);
        Logger.recordOutput("Gyro/GForce", gyroInputs.xyAcceleration / 9.81);
        for (var module : modules) {
            module.periodic();
        }

        // Stop moving when disabled
        if (DriverStation.isDisabled()) {
            for (var module : modules) {
                module.stop();
            }
        }
        // Log empty setpoint states when disabled
        if (DriverStation.isDisabled()) {
            Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
            Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
        }

        // Read wheel positions and deltas from each module
        SwerveModulePosition[] modulePositions = getModulePositions();
        SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
        for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
            moduleDeltas[moduleIndex] =
                    new SwerveModulePosition(
                            modulePositions[moduleIndex].distanceMeters
                                    - lastModulePositions[moduleIndex].distanceMeters,
                            modulePositions[moduleIndex].angle);
            lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
        }

        // Update gyro angle
        if (gyroInputs.connected) {
            // Use the real gyro angle
            rawGyroRotation = gyroInputs.yawPosition;
        } else {
            // Use the angle delta from the kinematics and module deltas
            Twist2d twist = kinematics.toTwist2d(moduleDeltas);
            rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
        }

        // Apply odometry update
        poseEstimator.update(rawGyroRotation, modulePositions);

        // Update field pose
        field.setRobotPose(getPose());
    }

    @AutoLogOutput(key = "Drive/IsRedAlliance")
    public boolean isRedAlliance() {
        return DriverStation.getAlliance().orElseGet(() -> Alliance.Blue) == Alliance.Red;
    }

    @AutoLogOutput(key = "AutoAlign/SelectedPose")
    private Pose2d selectedPose = null;

    @AutoLogOutput(key = "AutoAlign/Aligning?")
    private boolean aligning = false;

    @AutoLogOutput(key = "AutoAlign/AtGoal")
    private boolean alignedAtGoal() {
        final ChassisSpeeds chassisSpeeds = getChassisSpeeds();
        final double linearSpeed =
                Math.pow(chassisSpeeds.vxMetersPerSecond, 2)
                        + Math.pow(getChassisSpeeds().vyMetersPerSecond, 2);
        return translationPid.atSetpoint() && anglePid.atGoal() && linearSpeed < 0.1;
    }

    public Trigger alignedAtGoalTrigger() {
        return new Trigger(() -> alignedAtGoal() && aligning);
    }

    public Trigger aligningToGoal() {
        return new Trigger(() -> aligning);
    }

    /** Drives to nearest scoring spot until all pids at goal */
    public Command autoAlignToScoringSpot(AutoConstants.Side side) {
        return Commands.sequence(
                Commands.print("AutoDriving! " + side.toString()),
                selectNearestScoringSpot(side),
                alignSelectedSpot().until(() -> alignedAtGoal()));
    }

    public Command autoAlignToSource() {
        return Commands.sequence(
                Commands.print("AutoDriving to nearest source!"),
                selectNearestSource(),
                alignSelectedSpot().until(() -> alignedAtGoal()));
    }

    public ChassisSpeeds getChassisSpeeds() {
        return kinematics.toChassisSpeeds(getModuleStates());
    }

    /**
     * Choose the scoring spot based on nearest scoring spot. Will also reset the pids.
     *
     * @param side the side to score on
     * @return an Instant Command
     */
    public Command selectNearestScoringSpot(AutoConstants.Side side) {
        return selectAndResetAutoAlign(() -> AutoConstants.getNearestScoringSpot(getPose(), side));
    }

    public Command selectNearestSource() {
        return selectAndResetAutoAlign(() -> AutoConstants.getNearestSource(getPose()));
    }

    private Command selectAndResetAutoAlign(Supplier<Pose2d> goalPose) {
        return Commands.runOnce(
                () -> {
                    selectedPose = goalPose.get();
                    final Pose2d currentPose = getPose();
                    anglePid.reset(
                            currentPose.getRotation().getRadians(), getChassisSpeeds().omegaRadiansPerSecond);
                    translationPid.reset();
                },
                this);
    }

    /**
     * Drive by auto aim pids using an already chosen `selectedPose`
     *
     * @return
     */
    public Command alignSelectedSpot() {
        return alignByPids(
                () -> {
                    if (selectedPose == null) {
                        System.err.printf("SelectedPose was found to be null! Aligning to current pose");
                        selectedPose = getPose();
                    }
                    return selectedPose;
                });
    }

    private Command alignByPids(Supplier<Pose2d> goalSupplier) {
        return Commands.runEnd(
                () -> {
                    aligning = true;
                    final var goalPose = goalSupplier.get();
                    final var pose = getPose();

                    final var omega =
                            anglePid.calculate(
                                    pose.getRotation().getRadians(), goalPose.getRotation().getRadians());

                    final Translation2d delta = goalPose.getTranslation().minus(pose.getTranslation());
                    final Rotation2d velocityHeading = delta.getAngle();
                    final double distance = delta.getNorm(); // This works, check the source
                    final double speed =
                            MathUtil.clamp(
                                    Math.abs(translationPid.calculate(distance, 0)),
                                    0,
                                    AutoConstants.MAX_AUTOALIGN_LINEAR_SPEED);

                    final Translation2d velocity = new Translation2d(speed, 0).rotateBy(velocityHeading);

                    runVelocity(
                            ChassisSpeeds.fromFieldRelativeSpeeds(
                                    velocity.getX(), velocity.getY(), omega, getRotation()));

                    Logger.recordOutput("AutoAlign/GoalPose", goalPose);
                    Logger.recordOutput("AutoAlign/DeltaToGoal", delta);
                    Logger.recordOutput("AutoAlign/DistanceToGoal", distance);
                    Logger.recordOutput("AutoAlign/Omega", omega);
                    Logger.recordOutput("AutoAlign/Velocity", velocity);
                    Logger.recordOutput("AutoAlign/Speed", speed);
                },
                () -> {
                    stop();
                    aligning = false;
                },
                this);
    }

    /**
     * Runs the drive at the desired velocity.
     *
     * @param speeds Speeds in meters/sec
     */
    public void runVelocity(ChassisSpeeds speeds) {
        // Calculate module setpoints
        ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
        SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, SwerveConstants.MAX_LINEAR_SPEED);

        // Send setpoints to modules
        SwerveModuleState[] optimizedSetpointStates = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            // The module returns the optimized state, useful for logging
            optimizedSetpointStates[i] = modules[i].runSetpoint(setpointStates[i]);
        }

        // Log setpoint states
        Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
        Logger.recordOutput("SwerveStates/SetpointsOptimized", optimizedSetpointStates);
        Logger.recordOutput("ChassisSpeedsDiscrete", speeds);
    }

    /** Stops the drive. */
    public void stop() {
        runVelocity(new ChassisSpeeds());
    }

    /**
     * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
     * return to their normal orientations the next time a nonzero velocity is requested.
     */
    public void stopWithX() {
        Rotation2d[] headings = new Rotation2d[4];
        for (int i = 0; i < 4; i++) {
            headings[i] = SwerveConstants.MODULE_TRANSLATIONS[i].getAngle();
        }
        kinematics.resetHeadings(headings);
        stop();
    }

    /** Returns a command to run a quasistatic test in the specified direction. */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysId.quasistatic(direction);
    }

    /** Returns a command to run a dynamic test in the specified direction. */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysId.dynamic(direction);
    }

    /**
     * Returns a command to run a quasistatic spinning test in the specified direction,forward being
     * ccw
     */
    public Command sysIdSpinQuasistatic(SysIdRoutine.Direction direction) {
        return spinSysId.quasistatic(direction);
    }

    /**
     * Returns a command to run a dynamic test spinning in the specified direction, forward being ccw
     */
    public Command sysIdSpinDynamic(SysIdRoutine.Direction direction) {
        return spinSysId.dynamic(direction);
    }

    /** Returns the module states (turn angles and drive velocities) for all of the modules. */
    @AutoLogOutput(key = "SwerveStates/Measured")
    private SwerveModuleState[] getModuleStates() {
        SwerveModuleState[] states = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            states[i] = modules[i].getState();
        }
        return states;
    }

    /** Returns the module positions (turn angles and drive positions) for all of the modules. */
    private SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] states = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            states[i] = modules[i].getPosition();
        }
        return states;
    }

    /** Returns the current odometry pose. */
    @AutoLogOutput(key = "Odometry/Robot")
    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    /** Returns the current odometry rotation. */
    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    @AutoLogOutput
    public Rotation2d getGyroRotation() {
        if (gyroInputs.connected) {
            return gyroInputs.yawPosition.minus(gyroOffset);
        } else {
            return getRotation();
        }
    }

    /** Resets the current odometry pose. */
    public void setPose(Pose2d pose) {
        poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
    }

    /**
     * Adds a vision measurement to the pose estimator.
     *
     * @param visionPose The pose of the robot as measured by the vision camera.
     * @param timestamp The timestamp of the vision measurement in seconds.
     */
    public void addVisionMeasurement(Pose2d visionPose, double timestamp) {
        poseEstimator.addVisionMeasurement(visionPose, timestamp);
    }

    @AutoLogOutput private Rotation2d gyroOffset = new Rotation2d();

    public void offsetGyro() {
        gyroOffset = rawGyroRotation;
    }

    public void offsetGyro(Rotation2d offset) {
        gyroOffset = gyroOffset.plus(offset);
    }

    public void getSparks(ArrayList<SparkMax> sparks) {
        for (var module : modules) {
            module.getAllSparks(sparks);
        }
    }

    private void setDriveCurrentLimits(int amps) {
        for (var module : modules) {
            module.setDriveCurrentLimit(amps);
        }
    }

    /** Set the module drive current limits to the auto current limit */
    public void setTeleopCurrentLimit() {
        setDriveCurrentLimits(SwerveConstants.DrivingMotorTeleopCurrentLimit);
    }

    /** Set the module drive current limits to the auto current limit */
    public void setAutoCurrentLimit() {
        setDriveCurrentLimits(SwerveConstants.DrivingMotorAutoCurrentLimit);
    }

    public boolean isGyroConnected() {
        return gyroInputs.connected;
    }
}
