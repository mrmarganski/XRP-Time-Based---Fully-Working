// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.PS4Controller;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.xrp.XRPGyro;
import edu.wpi.first.wpilibj.xrp.XRPMotor;
import edu.wpi.first.wpilibj.xrp.XRPReflectanceSensor;
import edu.wpi.first.wpilibj.xrp.XRPRangefinder;
import edu.wpi.first.wpilibj.xrp.XRPServo;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
  private static final String kDefaultAuto = "Default";
  private static final String kLineFollowAuto = "Line Follow Auto";
  private String m_autoSelected;
  private final SendableChooser<String> m_chooser = new SendableChooser<>();

  // --- CONTROLLERS ---
  private final PS4Controller m_driverController = new PS4Controller(0);
  private final PIDController m_turnController = new PIDController(kP_GYRO_TELEOP, 0, 0);

  // --- MOTORS ---
  private final XRPMotor m_leftDrive = new XRPMotor(0);
  private final XRPMotor m_rightDrive = new XRPMotor(1);
  private final XRPServo m_servo = new XRPServo(4); // Servo is on PWM port 4 on the XRP board

  // --- SENSORS ---
  // NOTE: The XRP board has dedicated DIO ports for the encoders.
  // Left motor encoder is on DIO 4 and 5. Right motor encoder is on DIO 6 and 7.
  private final Encoder m_leftEncoder = new Encoder(4, 5);
  private final Encoder m_rightEncoder = new Encoder(6, 7);
  private final XRPGyro m_gyro = new XRPGyro();
  private final XRPRangefinder m_rangefinder = new XRPRangefinder();
  private final XRPReflectanceSensor m_reflectanceSensor = new XRPReflectanceSensor();

  // --- STATE VARIABLES ---
  private boolean m_lineFound = false; // For autonomous line following

  // This enum defines the states for the teleop "seek and follow" mode.
  private enum SeekState {
    IDLE, // The robot is under normal driver control.
    SCANNING, // The robot is actively sweeping left and right to find a line.
    FOLLOWING // The robot has found a line and is actively following it.
  }

  private SeekState m_seekState = SeekState.IDLE;
  private double m_initialScanHeading = 0.0;
  private int m_scanDirection = -1; // -1 for left, 1 for right

  // --- CONSTANTS ---
  // Autonomous constants
  private static final double TARGET_DISTANCE_INCHES = 20.0; // Target distance: 20 inches

  // Line Follower Constants
  // ** TUNING REQUIRED **
  // This is the threshold for detecting a line. Place the robot on the surface and
  // check the SmartDashboard values for "Left Reflectance" and "Right Reflectance".
  // This value should be between the reading for the line and the reading for the floor.
  private static final double LINE_THRESHOLD = 0.5;
  private static final double LINE_FOLLOW_SPEED = 0.3; // Speed to follow the line in auto
  private static final double TELEOP_LINE_FOLLOW_SPEED = 0.5; // Faster speed for teleop
  private static final double LINE_FOLLOW_TURN_GAIN = 0.5; // Proportional gain for turning

  // Ramping constants for default auto
  private static final double MIN_SPEED = 0.3; // The slowest speed the robot will go
  private static final double MAX_SPEED = 0.7; // The fastest speed the robot will go
  // The percentage of the total distance used to ramp up to full speed.
  private static final double RAMP_UP_PERCENT = 0.2; // Use first 20% of distance to ramp up
  // The percentage of the total distance used to ramp down to minimum speed.
  private static final double RAMP_DOWN_PERCENT = 0.4; // Use last 40% of distance to ramp down

  // Calculated ramp distances
  private static final double RAMP_UP_DISTANCE = TARGET_DISTANCE_INCHES * RAMP_UP_PERCENT;
  private static final double RAMP_DOWN_START_DISTANCE =
      TARGET_DISTANCE_INCHES * (1.0 - RAMP_DOWN_PERCENT);

  // Proportional gain for our gyro correction.
  private static final double kP_GYRO_AUTO = 0.025;
  private static final double kP_GYRO_TELEOP = 0.022;

  // Teleop constants
  private static final double SLOW_MODE_MULTIPLIER = 0.4; // 40% speed
  private static final double MAX_TELEOP_TURN_SPEED = 0.5; // Caps turn speed during heading-hold
  private static final double SAFETY_DISTANCE_INCHES = 6.0; // 6 inches

  // Servo constants (using degrees)
  private static final double SERVO_DEFAULT_VALUE = 90.0;
  private static final double SERVO_POSITION_ONE_VALUE = 0.0; // Square button
  private static final double SERVO_POSITION_TWO_VALUE = 180.0; // X (Cross) button

  // Encoder constants
  private static final double WHEEL_DIAMETER_INCHES = 2.36; // 60mm
  private static final double ENCODER_TICKS_PER_REVOLUTION = 585.6;
  private static final double INCHES_PER_TICK =
      (WHEEL_DIAMETER_INCHES * Math.PI) / ENCODER_TICKS_PER_REVOLUTION;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  @Override
  public void robotInit() {
    m_chooser.setDefaultOption("Default Auto", kDefaultAuto);
    m_chooser.addOption("Line Follow Auto", kLineFollowAuto);
    SmartDashboard.putData("Auto choices", m_chooser);

    m_rightDrive.setInverted(true);

    m_leftEncoder.setDistancePerPulse(INCHES_PER_TICK);
    m_rightEncoder.setDistancePerPulse(INCHES_PER_TICK);

    m_turnController.enableContinuousInput(-180, 180);

    m_gyro.reset();
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   */
  @Override
  public void robotPeriodic() {
    // --- SHUFFLEBOARD OUTPUT ---
    SmartDashboard.putNumber("Left Encoder Ticks", m_leftEncoder.get());
    SmartDashboard.putNumber("Right Encoder Ticks", m_rightEncoder.get());
    SmartDashboard.putNumber("Left Encoder Distance (in)", m_leftEncoder.getDistance());
    SmartDashboard.putNumber("Right Encoder Distance (in)", m_rightEncoder.getDistance());
    SmartDashboard.putNumber("Gyro Angle", m_gyro.getAngle());
    SmartDashboard.putNumber("Rangefinder Distance (in)", m_rangefinder.getDistanceInches());
    SmartDashboard.putNumber("Left Reflectance", m_reflectanceSensor.getLeftReflectanceValue());
    SmartDashboard.putNumber("Right Reflectance", m_reflectanceSensor.getRightReflectanceValue());
    SmartDashboard.putNumber("Servo Angle", m_servo.getAngle());
    SmartDashboard.putBoolean("Square Button Pressed", m_driverController.getSquareButton());
    SmartDashboard.putBoolean("X Button Pressed", m_driverController.getCrossButton());
  }

  /** This function is called once when autonomous is enabled. */
  @Override
  public void autonomousInit() {
    m_autoSelected = m_chooser.getSelected();
    System.out.println("Auto selected: " + m_autoSelected);

    m_leftEncoder.reset();
    m_rightEncoder.reset();
    m_gyro.reset();
    m_lineFound = false;
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    switch (m_autoSelected) {
      case kLineFollowAuto:
        // --- AUTONOMOUS LINE FOLLOWING ---
        if (!m_lineFound) {
          // State 1: Search for the line by driving forward
          if (m_reflectanceSensor.getLeftReflectanceValue() > LINE_THRESHOLD
              || m_reflectanceSensor.getRightReflectanceValue() > LINE_THRESHOLD) {
            m_lineFound = true;
          } else {
            m_leftDrive.set(0.2);
            m_rightDrive.set(0.2);
          }
        } else {
          // State 2: Follow the line
          followLine(LINE_FOLLOW_SPEED);
        }
        break;
      case kDefaultAuto:
      default:
        // --- AUTONOMOUS DRIVE FORWARD ---
        double averageDistance =
            (m_leftEncoder.getDistance() + m_rightEncoder.getDistance()) / 2.0;

        if (averageDistance < TARGET_DISTANCE_INCHES) {
          // --- Ramping Logic ---
          double currentSpeed;
          if (averageDistance < RAMP_UP_DISTANCE) {
            double rampProgress = averageDistance / RAMP_UP_DISTANCE;
            currentSpeed = MIN_SPEED + (MAX_SPEED - MIN_SPEED) * rampProgress;
          } else if (averageDistance > RAMP_DOWN_START_DISTANCE) {
            double distanceIntoRampDown = averageDistance - RAMP_DOWN_START_DISTANCE;
            double rampDownTotalDistance = TARGET_DISTANCE_INCHES - RAMP_DOWN_START_DISTANCE;
            double rampProgress = distanceIntoRampDown / rampDownTotalDistance;
            currentSpeed = MAX_SPEED - (MAX_SPEED - MIN_SPEED) * rampProgress;
          } else {
            currentSpeed = MAX_SPEED;
          }
          currentSpeed = Math.max(MIN_SPEED, currentSpeed);

          // --- Gyro Correction ---
          double angle = m_gyro.getAngle();
          double turnCorrection = kP_GYRO_AUTO * angle;
          double leftSpeed = currentSpeed + turnCorrection;
          double rightSpeed = currentSpeed - turnCorrection;

          m_leftDrive.set(leftSpeed);
          m_rightDrive.set(rightSpeed);
        } else {
          stopMotors();
        }
        break;
    }
  }

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
    m_seekState = SeekState.IDLE;
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {
    // --- SERVO CONTROL ---
    // This logic runs independently of the driving controls.
    if (m_driverController.getSquareButton()) {
      m_servo.setAngle(SERVO_POSITION_ONE_VALUE);
    } else if (m_driverController.getCrossButton()) {
      m_servo.setAngle(SERVO_POSITION_TWO_VALUE);
    } else {
      m_servo.setAngle(SERVO_DEFAULT_VALUE);
    }

    // --- GYRO RESET ---
    if (m_driverController.getCircleButtonPressed()) {
      System.out.println("Gyro Reset!");
      m_gyro.reset();
    }

    // ---DRIVE LOGIC HIERARCHY---
    // The code checks for driver inputs in a specific order of priority:
    // 1. Triangle Button (Seek & Follow): Overrides all other driving.
    // 2. R1 Button (Heading Hold): Overrides standard tank drive.
    // 3. Joysticks (Tank Drive): The default control method.
    // 4. L1 Button (Slow Mode): A modifier applied to any of the above.

    if (m_driverController.getTriangleButton()) {
      // --- MODE 1: SEEK & FOLLOW ---
      // On the first press, initialize the scanning state.
      if (m_seekState == SeekState.IDLE) {
        m_seekState = SeekState.SCANNING;
        m_initialScanHeading = m_gyro.getAngle();
        m_scanDirection = -1; // Start by scanning left
      }

      if (m_rangefinder.getDistanceInches() < SAFETY_DISTANCE_INCHES) {
        stopMotors();
        return; // Exit to prevent further driving
      }

      switch (m_seekState) {
        case SCANNING:
          if (m_reflectanceSensor.getLeftReflectanceValue() > LINE_THRESHOLD
              || m_reflectanceSensor.getRightReflectanceValue() > LINE_THRESHOLD) {
            m_seekState = SeekState.FOLLOWING;
          } else {
            // Sweep left and right using the gyro to find a line.
            double currentAngle = m_gyro.getAngle();
            double targetAngle = m_initialScanHeading + (45.0 * m_scanDirection);
            if ((m_scanDirection == -1 && currentAngle <= targetAngle)
                || (m_scanDirection == 1 && currentAngle >= targetAngle)) {
              m_scanDirection *= -1; // Reverse scan direction
            }
            targetAngle = m_initialScanHeading + (45.0 * m_scanDirection);

            double turnCorrection = -m_turnController.calculate(currentAngle, targetAngle);
            turnCorrection =
                Math.max(-MAX_TELEOP_TURN_SPEED, Math.min(MAX_TELEOP_TURN_SPEED, turnCorrection));

            double scanForwardSpeed = 0.2;
            m_leftDrive.set(scanForwardSpeed + turnCorrection);
            m_rightDrive.set(scanForwardSpeed - turnCorrection);
          }
          break;

        case FOLLOWING:
          followLine(TELEOP_LINE_FOLLOW_SPEED);
          break;

        case IDLE: // Should not be reached while button is held
          break;
      }
    } else {
      // --- MODE 2 & 3: REGULAR DRIVING ---
      m_seekState = SeekState.IDLE; // Reset state when button is released

      double leftSpeed;
      double rightSpeed;

      if (m_driverController.getR1Button()) {
        // --- MODE 2: HEADING HOLD ---
        double forward = -m_driverController.getLeftY();
        if (m_rangefinder.getDistanceInches() < SAFETY_DISTANCE_INCHES && forward > 0) {
          forward = 0;
        }

        double turnCorrection = -m_turnController.calculate(m_gyro.getAngle(), 0);
        turnCorrection =
            Math.max(-MAX_TELEOP_TURN_SPEED, Math.min(MAX_TELEOP_TURN_SPEED, turnCorrection));

        leftSpeed = forward + turnCorrection;
        rightSpeed = forward - turnCorrection;
      } else {
        // --- MODE 3: TANK DRIVE (DEFAULT) ---
        leftSpeed = -m_driverController.getLeftY();
        rightSpeed = -m_driverController.getRightY();

        // Safety stop for tank drive checks if both joysticks are pushing forward.
        if (m_rangefinder.getDistanceInches() < SAFETY_DISTANCE_INCHES
            && leftSpeed > 0
            && rightSpeed > 0) {
          leftSpeed = 0;
          rightSpeed = 0;
        }
      }

      // --- MODIFIER: SLOW MODE ---
      // This is applied to the calculated speed from either Heading Hold or Tank Drive.
      if (m_driverController.getL1Button()) {
        leftSpeed *= SLOW_MODE_MULTIPLIER;
        rightSpeed *= SLOW_MODE_MULTIPLIER;
      }

      m_leftDrive.set(leftSpeed);
      m_rightDrive.set(rightSpeed);
    }
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    stopMotors();
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {}

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {}

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** A helper method to stop both motors. */
  private void stopMotors() {
    m_leftDrive.set(0.0);
    m_rightDrive.set(0.0);
  }

  /**
   * A helper method for line following logic.
   *
   * @param speed The base forward speed for the robot to follow the line at.
   */
  private void followLine(double speed) {
    double leftValue = m_reflectanceSensor.getLeftReflectanceValue();
    double rightValue = m_reflectanceSensor.getRightReflectanceValue();

    // A simple proportional controller: the error is the difference between sensors.
    double error = rightValue - leftValue;
    double turnCorrection = LINE_FOLLOW_TURN_GAIN * error;

    double leftSpeed = speed + turnCorrection;
    double rightSpeed = speed - turnCorrection;

    m_leftDrive.set(leftSpeed);
    m_rightDrive.set(rightSpeed);
  }
}

