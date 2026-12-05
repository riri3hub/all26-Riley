// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

//import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.config.CurrentLimit;
import org.team100.lib.config.Friction;
import org.team100.lib.config.PIDConstants;
import org.team100.lib.dynamics.r.RDynamics;
import org.team100.lib.dynamics.r.RDynamicsAnalytic;
import org.team100.lib.framework.TimedRobot100;
import org.team100.lib.hid.DriverXboxControl;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.Logging;
import org.team100.lib.logging.RobotLog;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.motor.MotorPhase;
import org.team100.lib.motor.NeutralMode100;
import org.team100.lib.motor.ctre.Falcon500Motor;
import org.team100.lib.motor.rev.NeoVortexCANSparkMotor;
import org.team100.lib.profile.r1.TrapezoidProfileR1;
import org.team100.lib.reference.r1.ProfileReferenceR1;
import org.team100.lib.reference.r1.ReferenceR1;
import org.team100.lib.sensor.position.incremental.IncrementalEncoder;
import org.team100.lib.subsystems.r1.DualAngularSubsystem;
import org.team100.lib.util.CanId;
import org.team100.lib.util.Startup;
import static org.team100.lib.util.TriggerUtil.whileTrue;
import static org.team100.lib.util.TriggerUtil.onTrue;

/**
 * The methods in this class are called automatically corresponding to each
 * mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the
 * package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot100 {
  private static final String kDefaultAuto = "Default";
  private static final String kCustomAuto = "My Auto";
  private String m_autoSelected;
  private final SendableChooser<String> m_chooser = new SendableChooser<>();

  /**
   * This function is run when the robot is first started up and should be used
   * for any
   * initialization code.
   */
  private final Falcon500Motor m_motor;
  // private final Nosepicker m_nosepicker;
  private final DualAngularSubsystem m_subsystem;
  private double m_velocityf = 0;
  private double m_dutyCycle;
  private DriverXboxControl m_controller;

  public Robot() {
    Startup.start();
    LoggerFactory log = Logging.root();
    RobotLog robotLog = new RobotLog(log);
    TotalCurrentLog currentLog = robotLog.totalCurrentLog();
    m_controller = new DriverXboxControl(log, 0);

    System.out.println("Initializing motors");

    CanId canIdL = new CanId(2);
    CanId canIdR = new CanId(5);
    NeutralMode100 neutral = NeutralMode100.BRAKE;
    MotorPhase phaseL = MotorPhase.FORWARD;
    MotorPhase phaseR = MotorPhase.REVERSE;
    CurrentLimit limit = new CurrentLimit(110, 40);
    double gearRatio = 25;
    double initialPosition = 0.0;
    Friction friction = new Friction(0, 0, 0, 0);
    PIDConstants pid = PIDConstants.makePositionPID(1);
    RDynamics dynamics = RDynamicsAnalytic.thinRod(1, 0.5);
    double xtolerance = 0.01;
    double vtolerance = 0.01;
    TrapezoidProfileR1 profile = new TrapezoidProfileR1(0.5, 1.2, xtolerance);
    ReferenceR1 ref = new ProfileReferenceR1(log, () -> profile, xtolerance, vtolerance);

    m_subsystem = new DualAngularSubsystem(
        log, currentLog, canIdL, canIdR, neutral, phaseL, phaseR, limit,
        friction, pid, gearRatio, initialPosition, dynamics, ref, xtolerance, vtolerance, true);
    m_subsystem.setDefaultCommand(m_subsystem.stop());

    m_motor = new Falcon500Motor(
        log.name("falcon motor"),
        currentLog,
        new CanId(18),
        NeutralMode100.BRAKE,
        MotorPhase.FORWARD,
        new CurrentLimit(250, 30),
        new Friction(0, 0, 0, 0),
        PIDConstants.makePositionPID(10));
    // m_nosepicker = new Nosepicker();
    whileTrue(m_controller::start, m_subsystem.zero().withName("zero"));
    whileTrue(m_controller::a, m_subsystem.position(0).withName("in"));
    whileTrue(m_controller::b, m_subsystem.position(1.5).withName("out"));
    whileTrue(m_controller::leftBumper, m_subsystem.velocity(-0.1).withName("negative"));
    whileTrue(m_controller::rightBumper, m_subsystem.velocity(0.1).withName("positive"));
    whileTrue(m_controller::back, m_subsystem.voltage(0.5).withName("voltage"));
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items
   * like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>
   * This runs after the mode specific periodic functions, but before LiveWindow
   * and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    Takt.update();
    Cache.refresh();
    CommandScheduler.getInstance().run();

    LogPoller.log();

    // System.out.printf("position %.1f deg%n", positionDeg);
  }

  /**
   * This autonomous (along with the chooser code above) shows how to select
   * between different
   * autonomous modes using the dashboard. The sendable chooser code works with
   * the Java
   * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the
   * chooser code and
   * uncomment the getString line to get the auto name from the text box below the
   * Gyro
   *
   * <p>
   * You can add additional auto modes by adding additional comparisons to the
   * switch structure
   * below with additional strings. If using the SendableChooser make sure to add
   * them to the
   * chooser code above as well.
   */
  @Override
  public void autonomousInit() {
    m_autoSelected = m_chooser.getSelected();
    // m_autoSelected = SmartDashboard.getString("Auto Selector", kDefaultAuto);
    System.out.println("Auto selected: " + m_autoSelected);
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    switch (m_autoSelected) {
      case kCustomAuto:
        // Put custom auto code here
        break;
      case kDefaultAuto:
      default:

        // Put default auto code here
        break;
    }
  }

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {

    // Bindings
    // whileTrue(m_controller::a, m_nosepicker.openGrabber);
    // whileTrue(m_controller::y, m_nosepicker.closeGrabber);
    // whileTrue(m_controller::x, m_nosepicker.stopGrabber);

    if (m_controller.y()) {
      m_motor.setDutyCycle(0.05);
    }
    if (m_controller.x()) {
      m_motor.setDutyCycle(-0.05);
    }

    // if(m_controller.b()){
    // m_nosepicker.closeGrabber();
    // }
    // if(m_controller.a()){
    // m_nosepicker.openGrabber();
    // // m_nosepicker.testMotor1(50);
    // }

    // if(m_controller.y()){
    // m_nosepicker.stopGrabber();
    // m_nosepicker.resetGrabber();
    // }
    // if(m_controller.x()){
    // m_nosepicker.stopGrabber();
    // }

    // m_dutyCycle = m_controller.leftY()/30.0;
    // m_motor.setDutyCycle(m_dutyCycle);

  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {
  }

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {
  }

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
  }
}
