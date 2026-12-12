// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import frc.robot.Constants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.util.RobotIdentity;
// import frc.robot.commands.InverseKinematics;
import frc.robot.util.SmarterDashboard;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.AutoLogOutput;

public class Elevator implements Mechanism {
    // private InverseKinematics ik = new InverseKinematics();

    private double elevatorOffset = Constants.IDENTITY == RobotIdentity.EVE ? 0.6814 : 0.0;

    private boolean isCoral = true;
    private boolean isAligning = false;
    private boolean isZeroing = false;

    public static enum ElevatorMode {
        STOWED,
        STATION,
        LEVEL_TWO,
        LEVEL_THREE,
        LEVEL_FOUR,
        ALGAE_LOW,
        ALGAE_HIGH,
        BARGE,
    }

    private ElevatorMode elevatorMode = ElevatorMode.STOWED;

    private ElevatorIO io;
    //private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

    /** Creates a new Elevator. */
    public Elevator(ElevatorIO io) {
        this.io = io;
    }

    public void logIo() {
        //io.updateInputs(inputs);
        //Logger.processInputs("Elevator", inputs);

        MechVisualizer.getInstance().updateElevatorHeight(getElevatorPositionMeters());


        SmarterDashboard.putNumber("Elevator/Offset", elevatorOffset);
        SmarterDashboard.putString("Elevator Mode", elevatorMode.toString());
        SmarterDashboard.putBoolean("Elevator/IsCoral", isCoral);
        SmarterDashboard.putNumber("Elevator/Position Inches", getElevatorPositionInches());
        SmarterDashboard.putNumber("Elevator/Velocity (in/sec)", getElevatorVelocityInchesPerSecond());
        SmarterDashboard.putNumber("Elevator/Position Rots", getElevatorPositionRots());
        SmarterDashboard.putNumber("Elevator/Velocity (rot/sec)", getElevatorVelocity_RotsPerSecond());
    }

    public Command setElevatorPosition() {
        return run(co -> {
            double setpoint = ElevatorConstants.STOWED_ROT + elevatorOffset;

            if (elevatorMode == ElevatorMode.STOWED) {
                setpoint = ElevatorConstants.STOWED_ROT + elevatorOffset;
            } else if (elevatorMode == ElevatorMode.STATION) {
                if (isAligning) {
                    setpoint = ElevatorConstants.OBSTRUCTED_STATION_ROT + elevatorOffset;
                } else {
                    setpoint = ElevatorConstants.STATION_ROT + elevatorOffset;
                }
                if (Constants.IDENTITY == RobotIdentity.EVE) {
                    double eveAdjustInches = -2;
                    setpoint +=
                            eveAdjustInches * ElevatorConstants.GEAR_RATIO / (Math.PI * ElevatorConstants.PULLEY_DIAMETER);
                }
            }
            if (isCoral) {
                if (elevatorMode == ElevatorMode.LEVEL_TWO) {
                    // setpoint = ik.getElevatorHeightRots(AlignConstants.REEF_ALIGN_TZ, AlignConstants.L2_HEIGHT)
                    //         + elevatorOffset;
                    setpoint = ElevatorConstants.LEVEL_TWO_ROT + elevatorOffset;

                } else if (elevatorMode == ElevatorMode.LEVEL_THREE) {
                    // setpoint =
                    //         Math.max(-1, ik.getElevatorHeightRots(AlignConstants.REEF_ALIGN_TZ,
                    // AlignConstants.L3_HEIGHT))
                    //                 + elevatorOffset;
                    setpoint = ElevatorConstants.LEVEL_THREE_ROT + elevatorOffset;

                } else if (elevatorMode == ElevatorMode.LEVEL_FOUR) {
                    // if (RobotState.isAutonomous()) {
                    //     setpoint = ik.getElevatorHeightRots(AlignConstants.REEF_ALIGN_TZ, AlignConstants.L4_HEIGHT)
                    //             + elevatorOffset
                    //             - 0.4;
                    // } else {
                    //     setpoint = ik.getElevatorHeightRots(AlignConstants.REEF_ALIGN_TZ, AlignConstants.L4_HEIGHT)
                    //             + elevatorOffset
                    //             + 0.6;
                    // }

                    setpoint = ElevatorConstants.LEVEL_FOUR_ROT + elevatorOffset;
                }
            } else if (!isCoral) {
                if (elevatorMode == ElevatorMode.LEVEL_TWO) {
                    setpoint = ElevatorConstants.ALGAE_LOW_ROT + elevatorOffset;
                } else if (elevatorMode == ElevatorMode.LEVEL_THREE) {
                    setpoint = ElevatorConstants.ALGAE_HIGH_ROT + elevatorOffset;
                } else if (elevatorMode == ElevatorMode.LEVEL_FOUR) {
                    setpoint = ElevatorConstants.BARGE_ROT + elevatorOffset;
                }
            }

            if (!isZeroing) {
                io.reachGoal(setpoint);
            } else {
                io.setSpeed(0);
            }

            SmarterDashboard.putNumber("Elevator/Setpoint", setpoint);
            // Logger.recordOutput("Elevator/Align Setpoint", RobotContainer.align.getElevatorHeightRots() +
            // elevatorOffset);
        }).named("SET ELEVATOR POSITION");
    }

    public Command homeElevator() {
        return run(co -> {
            io.setSpeed(0);
        }).named("HOME ELEVATOR");
    }

    public Command zeroElevator() {
        return run(co -> {
            //SmarterDashboard.putNumber("Elevator/New Zero Diff", 0 - inputs.positionRots);
            io.setPosition(0);
            elevatorOffset = 0;
        }).named("ZERO ELEVATOR");
        
    }

    public Command stopElevator() {
        return run(co -> {
            io.setSpeed(0);
        }).named("STOP ELEVATOR");
        
    }

    public double getElevatorPositionRots() {
        //return inputs.positionRots;
        return 0.0;
    }

    public double getElevatorVelocity_RotsPerSecond() {
        //return inputs.velocityRps;
        return 0.0;
    }

    public double getElevatorPositionInches() {
        return getElevatorPositionRots() * ElevatorConstants.kRotationToInches;
    }

    public double getElevatorPositionMeters() {
        return Units.inchesToMeters(getElevatorPositionInches());
    }

    public double getElevatorVelocityInchesPerSecond() {
        return getElevatorVelocity_RotsPerSecond() * ElevatorConstants.kRotationToInches;
    }

    public ElevatorMode getElevatorMode() {
        return elevatorMode;
    }

    public Command changeElevatorOffset(double value) {
        return run(co -> {
            elevatorOffset += value;
        }).named("CHANGE ELEVATOR OFFSET");
        
    }

    public Command setElevatorMode(ElevatorMode state) {
        return run(co -> {
            elevatorMode = state;
        }).named("SET ELEVATOR MODE");
    }

    public Command setCoral(boolean coral) {
        return run(co -> {
            isCoral = coral;
        }).named("SET CORAL");
    }

    public boolean getIsCoral() {
        return isCoral;
    }

    public Command setAligning(boolean flag) {
        return run(co -> {
            isAligning = flag;
        }).named("SET ALIGNING");
    }

    public Command setZeroing(boolean flag) {
        return run(co -> {
            isZeroing = flag;
        }).named("SET ZEROING");
    }

    public Command resetAdjust() {
        return run(co -> {
            elevatorOffset = 0;
        }).named("RESET ADJUST");
    }

    public Command ElevatorHold() {
        return run(co -> {
            co.await(setElevatorPosition());
        }).named("ELEVATOR HOLD");
    }
}
