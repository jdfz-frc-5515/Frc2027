// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.events.EventTrigger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Library.ImprovedCommandXboxController;
import frc.robot.commands.WaitLLCmd;
import frc.robot.commands.fineTuneDrivetrainCmd;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.LimelightModule;
import frc.robot.utils.Global;
import frc.robot.utils.MessageSender;
import frc.robot.utils.SmartDashboardEx;

public class RobotContainer {
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private final Telemetry logger = new Telemetry(MaxSpeed);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    private StructArrayPublisher<SwerveModuleState> swerveStatePublisher;

    public static final ImprovedCommandXboxController m_driverController = new ImprovedCommandXboxController(0);

    Command m_autoPath;

    private List<Trigger> pathplannerEvents = new ArrayList<Trigger>();

    private final StructPublisher<Pose2d> robotPosPublisher = NetworkTableInstance.getDefault()
        .getStructTopic("MyPose", Pose2d.struct).publish();

    private final double HEADING_RED = 0;
    private final double HEADING_BLUE = 0;

    public RobotContainer() {
        try {
            configureBindings();
        }
        catch(Exception e) {
            MessageSender.logException(e.toString());
        }
    }

    // 1秒20帧，要震动几帧
    int m_driverController1RumbleFrameCount = 0;
    public void runRumbleController1(int frame) {
        m_driverController1RumbleFrameCount = frame;
    }

    public void runRumble(int frame) {
        runRumbleController1(frame);
    }

    private void updateRumble() {
        if (m_driverController1RumbleFrameCount > 0) {
            m_driverController.runmble(true);
            m_driverController1RumbleFrameCount--;
        }
        else {
            m_driverController.runmble(false);
        }
    }

    private void configureBindings() throws Exception {
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());

        swerveStatePublisher = NetworkTableInstance.getDefault()
            .getStructArrayTopic("/MyStates", SwerveModuleState.struct).publish();

        drivetrain.setDefaultCommand(
            drivetrain.run(() -> drivetrain.driveFieldCentric(m_driverController))
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        // setHeading here for auto 
        double headingAngle = HEADING_BLUE;  // HEADING_RED or HEADING_BLUE;
        if (Constants.alliance == Alliance.Red) {
            headingAngle = HEADING_RED;
        }

        drivetrain.resetHeadingForOdo(headingAngle);

        configureDriver1Bindings();
        registerPathplannerEventsAndNamedCommands();

        drivetrain.registerTelemetry(logger::telemeterize);

        m_autoPath = createAutoCommand(Constants.auto_path);
    }

    private void configureDriver1Bindings() throws Exception {
        // reset the field-centric heading on back button press
        // 设头
        m_driverController.back().onTrue(drivetrain.runOnce(() -> drivetrain.setFieldCentric()));

        // 机器移动微调，前后左右平移
        m_driverController.povUp().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 0));
        m_driverController.povLeft().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 1));
        m_driverController.povDown().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 2));
        m_driverController.povRight().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 3));

        // 用视觉重新校准陀螺仪零位
        m_driverController.start().onTrue(new InstantCommand(()-> {
            drivetrain.reseedGyroByVision();
        }));
    }

    private void registerPathplannerEventsAndNamedCommands() {
        regPPEnC("WAIT_LL", new WaitLLCmd());
    }

    private void regPPEnC(String name, Command cmd) {
        NamedCommands.registerCommand(name, cmd);
        pathplannerEvents.add(new EventTrigger(name).onTrue(cmd));
    }

    private Command createAutoCommand(String autoName) {
        if (autoName == null || autoName.isEmpty()) {
            return null;
        }
        try {
            return new PathPlannerAuto(autoName);
        }
        catch (Exception e) {
            MessageSender.logException(e.toString());
            return null;
        }
    }

    public Command getAutonomousCommand() {
        return m_autoPath;
    }

    public void update() {
        updateRumble();
        Global.update();
        Pose2d pos = drivetrain.getPose();

        swerveStatePublisher.set(drivetrain.getModuleStates());
        robotPosPublisher.set(pos);
    }

    public void updateAlways() {
    }

    public void telInit() {
        LimelightModule.setSmartMode(true);
    }

    public void autoInit() {
        drivetrain.resetPose(Constants.auto_start_pos);
        LimelightModule.resetIsSeen();
        LimelightModule.setSmartMode(false);
    }

    public void onDisabled() {
        SmartDashboardEx.flush();
    }
}
