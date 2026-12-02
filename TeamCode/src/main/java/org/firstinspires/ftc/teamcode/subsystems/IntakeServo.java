package org.firstinspires.ftc.teamcode.subsystems;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.hardware.impl.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeServo implements Subsystem {

    private static IntakeServo INSTANCE = null;

    private final Telemetry telemetry;

    // Left and right positional intake servos
    private final ServoEx leftIntakeServo =
            new ServoEx("leftIntakeServo");

    private final ServoEx rightIntakeServo =
            new ServoEx("rightIntakeServo");

    /*
     * CALIBRATED SERVO POSITIONS
     *
     * These values can be adjusted independently
     * to compensate for differences between the
     * LH and RH servos and mechanical linkage.
     */

    // LEFT HAND SERVO
    private static final double LH_RETRACT_POSITION = 0.00;
    private static final double LH_ADVANCE_POSITION = 0.70;

    // RIGHT HAND SERVO
    private static final double RH_RETRACT_POSITION = 1.00;
    private static final double RH_ADVANCE_POSITION = 0.30;

    // Track commanded positions for telemetry
    private double currentLeftPosition = LH_RETRACT_POSITION;
    private double currentRightPosition = RH_RETRACT_POSITION;

    private IntakeServo(Telemetry telemetry) {

        this.telemetry = telemetry;

        // Start with intake retracted
        retract();
    }

    /**
     * Create/get subsystem instance.
     */
    public static IntakeServo getInstance(Telemetry telemetry) {

        if (INSTANCE == null) {
            INSTANCE = new IntakeServo(telemetry);
        }

        return INSTANCE;
    }

    /**
     * Get existing subsystem instance.
     */
    public static IntakeServo getInstance() {

        if (INSTANCE == null) {
            throw new IllegalStateException(
                    "IntakeServo subsystem is not initialized yet");
        }

        return INSTANCE;
    }

    /**
     * Set LH and RH servo positions independently.
     */
    private void setIntakePosition(
            double leftPosition,
            double rightPosition) {

        // Clamp LH position to valid servo range
        leftPosition =
                Math.max(
                        0.0,
                        Math.min(1.0, leftPosition));

        // Clamp RH position to valid servo range
        rightPosition =
                Math.max(
                        0.0,
                        Math.min(1.0, rightPosition));

        currentLeftPosition = leftPosition;
        currentRightPosition = rightPosition;

        leftIntakeServo.setPosition(leftPosition);
        rightIntakeServo.setPosition(rightPosition);
    }

    /**
     * Advance both intake servos.
     *
     * Can be called directly from Pedro IVY autonomous:
     *
     * instant(() -> intakeServo.advance())
     */
    public void advance() {

        setIntakePosition(
                LH_ADVANCE_POSITION,
                RH_ADVANCE_POSITION);
    }
    /**
     * Retract the intake approximately 180 degrees.
     *
     * Can be called directly from Pedro IVY autonomous.
     *
     * Left Servo:  0.60 -> 0.00
     * Right Servo: 0.40 -> 1.00
     */
    
    /**
     * Retract both intake servos.
     *
     * Can be called directly from Pedro IVY autonomous:
     *
     * instant(() -> intakeServo.retract())
     */
    public void retract() {

        setIntakePosition(
                LH_RETRACT_POSITION,
                RH_RETRACT_POSITION);
    }

    /**
     * NextFTC TeleOp command:
     * Advance intake.
     */
    public final Command advanceCommand =
            new InstantCommand(this::advance)
                    .requires(this);

    /**
     * NextFTC TeleOp command:
     * Retract intake.
     */
    public final Command retractCommand =
            new InstantCommand(this::retract)
                    .requires(this);

    /**
     * Periodic telemetry.
     */
    @Override
    public void periodic() {

        telemetry.addData(
                "<===== Intake Servo =====>",
                "");

        telemetry.addData(
                "LH Posn",
                "%.2f",
                currentLeftPosition);

        telemetry.addData(
                "RH Posn",
                "%.2f",
                currentRightPosition);

        boolean advanced =
                Math.abs(
                        currentLeftPosition
                                - LH_ADVANCE_POSITION) < 0.01
                &&
                Math.abs(
                        currentRightPosition
                                - RH_ADVANCE_POSITION) < 0.01;

        boolean retracted =
                Math.abs(
                        currentLeftPosition
                                - LH_RETRACT_POSITION) < 0.01
                &&
                Math.abs(
                        currentRightPosition
                                - RH_RETRACT_POSITION) < 0.01;

        telemetry.addData(
                "State",
                advanced
                        ? "ADVD"
                        : retracted
                        ? "RETD"
                        : "MID");
    }
}
