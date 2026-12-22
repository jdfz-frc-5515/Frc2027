// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.events.EventTrigger;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine;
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

    private StructArrayPublisher<SwerveModuleVelocity> swerveStatePublisher;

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
            .getStructArrayTopic("/MyStates", SwerveModuleVelocity.struct).publish();

        // 默认命令兜底：没有其它命令占用底盘时，回到摇杆操控；摇杆回中即为停止，
        // 这样任何命令结束/被中断后都不会残留上一次的速度请求。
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
        if (Constants.alliance == Alliance.RED) {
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
        m_driverController.view().onTrue(drivetrain.runOnce(() -> drivetrain.setFieldCentric()));

        // 机器移动微调，前后左右平移
        m_driverController.dpadUp().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 0));
        m_driverController.dpadLeft().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 1));
        m_driverController.dpadDown().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 2));
        m_driverController.dpadRight().whileTrue(new fineTuneDrivetrainCmd(drivetrain, 3));

        // 用视觉重新校准陀螺仪零位
        m_driverController.menu().onTrue(new InstantCommand(()-> {
            drivetrain.reseedGyroByVision();
        }));

        configureSysIdBindings();
    }

    /**
     * SysId 表征测试的手柄绑定（对应文档"创建辨识例程"中把测试工厂绑到按键的做法）。
     * <p>按住 leftBumper 作为安全键，再配合四个动作键执行四次测试，松开按键立即中断测试：
     * <ul>
     * <li>leftBumper + Y：准静态正向 (quasistatic forward)</li>
     * <li>leftBumper + A：准静态反向 (quasistatic reverse)</li>
     * <li>leftBumper + X：动态正向 (dynamic forward)</li>
     * <li>leftBumper + B：动态反向 (dynamic reverse)</li>
     * </ul>
     * <p>rightBumper 循环切换被表征的对象（平移 / 转向 / 旋转），当前选择显示在
     * SmartDashboard 的 SysId/Target 上。同一份日志里只做一轮测试，做完用 Tuner X
     * 把 hoot 日志转成 wpilog 再导入 SysId。
     */
    private void configureSysIdBindings() {
        m_driverController.rightBumper().onTrue(new InstantCommand(drivetrain::cycleSysIdTarget));

        m_driverController.leftBumper().and(m_driverController.y())
            .whileTrue(drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
        m_driverController.leftBumper().and(m_driverController.a())
            .whileTrue(drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
        m_driverController.leftBumper().and(m_driverController.x())
            .whileTrue(drivetrain.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
        m_driverController.leftBumper().and(m_driverController.b())
            .whileTrue(drivetrain.sysIdDynamic(SysIdRoutine.Direction.REVERSE));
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

        SmartDashboardEx.putString("SysId/Target", drivetrain.getSysIdTarget().name());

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
