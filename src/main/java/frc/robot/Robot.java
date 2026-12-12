// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.system.RobotController;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import frc.robot.subsystems.elevator.MechVisualizer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

public class Robot extends LoggedRobot {
    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;
    private final Scheduler scheduler;

    public Robot() {
        Logger.recordMetadata("2025RobotCode", "Comp Bot Code"); // Set a metadata value
        Logger.recordMetadata("Identity/Rio Serial", RobotController.getSerialNumber());
        Logger.recordMetadata("Identity/Name", Constants.IDENTITY.name());

        // Set up data receivers & replay source
        switch (Constants.currentMode) {
            case REAL:
                // Running on a real robot, log to a USB stick ("/U/logs")
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case SIM:
                // Running a physics simulator, log to NT
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case REPLAY:
                // Replaying a log, set up replay source
                setUseTiming(false); // Run as fast as possible
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
                break;
        }

        Logger.start();

        m_robotContainer = new RobotContainer();

        scheduler = Scheduler.getDefault();
        scheduler.addPeriodic(() -> m_robotContainer.periodic());
    }

    @Override
    public void robotPeriodic() {
        scheduler.run();
        MechVisualizer.getInstance().periodic();
    }

    @Override
    public void disabledInit() {
        scheduler.cancelAll();
        //m_robotContainer.resetSimulation();
    }

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        /*m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
           scheduler.schedule(m_autonomousCommand);
        }*/
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {
        if (m_autonomousCommand != null) {
           scheduler.cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopInit() {
        //scheduler.schedule(m_robotContainer.teleopPeriodic());
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void utilityInit() {
        scheduler.cancelAll();
    }

    @Override
    public void utilityPeriodic() {}
    @Override
    public void utilityExit() {}

    @Override
    public void simulationPeriodic() {
        //m_robotContainer.displaySimFieldToAdvantageScope();
    }
}
