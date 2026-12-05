package frc.robot;

import org.team100.lib.config.CurrentLimit;
import org.team100.lib.config.Friction;
import org.team100.lib.config.PIDConstants;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.Logging;
import org.team100.lib.logging.RobotLog;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.mechanism.RotaryMechanism;
import org.team100.lib.motor.MotorPhase;
import org.team100.lib.motor.NeutralMode100;
import org.team100.lib.motor.rev.NeoVortexCANSparkMotor;
import org.team100.lib.util.CanId;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Nosepicker extends SubsystemBase {
    private final NeoVortexCANSparkMotor m_motor1;
    private final NeoVortexCANSparkMotor m_motor2;
    private final RotaryMechanism rotary1;
    private final RotaryMechanism rotary2;
    private final double TORQUE_NM = 3.6;
    // work up stator to 211
    private final CurrentLimit CURRENT_LIMIT = new CurrentLimit(110, 40); 
    private double OPEN = -6.283;
    private double CLOSED = 1.55;
    Command closeGrabber;
    Command openGrabber;
    Command stopGrabber;
    Command resetGrabber;
    public Nosepicker() {
        LoggerFactory log = Logging.root();
        RobotLog robotLog = new RobotLog(log);
        TotalCurrentLog currentLog = robotLog.totalCurrentLog();
        System.out.println("Initializing motors");
        m_motor1 = new NeoVortexCANSparkMotor(
                log.name("vortex motor L"),
                currentLog,
                new CanId(2), 
                NeutralMode100.BRAKE,
                MotorPhase.REVERSE, 
                CURRENT_LIMIT,
                new Friction(0, 0, 0, 0),
                PIDConstants.makePositionPID(40), // maybe increase?
                0,
                0);
        m_motor2 = new NeoVortexCANSparkMotor(
                log.name("vortex motor R"),
                currentLog,
                new CanId(5), 
                NeutralMode100.BRAKE,
                MotorPhase.FORWARD,
                CURRENT_LIMIT,
                new Friction(0, 0, 0, 0),
                PIDConstants.makePositionPID(40), // maybe increase?
                0,
                0);
        rotary1 = new RotaryMechanism(
                log.name("rotary 2 L"),
                m_motor1,
                m_motor1.encoder(),
                0,
                1,
                OPEN,
                CLOSED);
        rotary2 = new RotaryMechanism(
                log.name("rotary 5 R"),
                m_motor2,
                m_motor2.encoder(),
                0,
                1,
                OPEN,
                CLOSED);
        closeGrabber = new closeCommand(rotary1, rotary2, CLOSED);
        openGrabber = new openCommand(rotary1, rotary2, OPEN);
        stopGrabber = new stopCommand(rotary1, rotary2);
        resetGrabber = new stopCommand(rotary1, rotary2);
    }

    // public void closeGrabberM() {
    //     rotary1.setUnwrappedPosition(CLOSED, 0, TORQUE_NM);
    //     rotary2.setUnwrappedPosition(CLOSED, 0, TORQUE_NM);
    // }

    public void openGrabberM() {
        rotary1.setUnwrappedPosition(OPEN, 0, TORQUE_NM);
        rotary2.setUnwrappedPosition(OPEN, 0, TORQUE_NM);
    }

    // public void stopGrabberM() {
    //     rotary1.stop();
    //     rotary2.stop();
    // }

    public void resetGrabberM() {
        rotary1.setUnwrappedEncoderPositionRad(0);
        rotary2.setUnwrappedEncoderPositionRad(0);
    }

    public void testMotor1(int velocityRad_S) {
        rotary1.setVelocity(velocityRad_S, TORQUE_NM);
        rotary2.stop();
    }

    public void testMotor2(int velocityRad_S) {
        rotary1.stop();
        rotary2.setVelocity(velocityRad_S, TORQUE_NM);
    }

}