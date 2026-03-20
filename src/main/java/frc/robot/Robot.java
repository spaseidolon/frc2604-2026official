// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
//import com.ctre.phoenix6.controls.Follower;
//import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
//import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

//import edu.wpi.first.util.sendable.SendableRegistry;
//import edu.wpi.first.wpilibj.DutyCycle;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.TimedRobot;
//import edu.wpi.first.wpilibj.drive.DifferentialDrive;
//import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;

public class Robot extends TimedRobot {
 // private final DifferentialDrive m_robotDrive;
  private final Joystick j_driver;
  private final Joystick j_operator;


  //Controls Mapping
  private final int driverLeftAxis = 1;
  private final int driverRightAxis = 5;

  private final int driverSplitAxis = 2;


  private final int operatorIntakeRun = 1;
  private final int operatorShooterRun = 6;


  //Constants
  private final double c_shootPower = 0.5;
  private final double c_intakeDeployPower = 0.3;
  private final double c_intakePower = 0.8;


  //Drivetrain Initialization
  private final TalonFX m_leftDriveMotor = new TalonFX(2);
  private final TalonFX m_leftDriveMotor2 = new TalonFX(4);
  private TalonFXConfiguration leftDriveMotorConfiguration = new TalonFXConfiguration();

  private final TalonFX m_rightDriveMotor = new TalonFX(3);
  private final TalonFX m_rightDriveMotor2 = new TalonFX(5);
  private TalonFXConfiguration rightDriveMotorConfiguration = new TalonFXConfiguration();


  //Shooter Initialization
  private final TalonFX m_Shooter = new TalonFX(8);
  private TalonFXConfiguration shooterConfiguration = new TalonFXConfiguration();


  //Intake Initialization
  private final TalonFX m_Intake = new TalonFX(6);
  private TalonFXConfiguration intakeConfiguration = new TalonFXConfiguration();

  private final SparkMax m_IntakeDeploy = new SparkMax(7, MotorType.kBrushless);
  private SparkMaxConfig intakeDeployConfig = new SparkMaxConfig();


  /** Called once at the beginning of the robot program. */
  public Robot() {
    //Left Drive config
    leftDriveMotorConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    leftDriveMotorConfiguration.CurrentLimits.StatorCurrentLimit = 100;
    leftDriveMotorConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;
    leftDriveMotorConfiguration.MotorOutput.DutyCycleNeutralDeadband = 0.1;
    m_leftDriveMotor.getConfigurator().apply(leftDriveMotorConfiguration);
    m_leftDriveMotor2.getConfigurator().apply(leftDriveMotorConfiguration);
    //Right Drive config
    //Copies all common configs from left side
    rightDriveMotorConfiguration = leftDriveMotorConfiguration;
    //Switches inversion
    rightDriveMotorConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    //Push to controllers
    m_rightDriveMotor.getConfigurator().apply(rightDriveMotorConfiguration);
    m_rightDriveMotor2.getConfigurator().apply(rightDriveMotorConfiguration);

    //Intake Motor Config
    intakeConfiguration.CurrentLimits.StatorCurrentLimit = 40;
    intakeConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;
    m_Intake.getConfigurator().apply(intakeConfiguration);

    //Intake Deploy Config
    intakeDeployConfig.smartCurrentLimit(5);
    intakeDeployConfig.secondaryCurrentLimit(10);
    //m_IntakeDeploy.configure(intakeDeployConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);


    //Shooter Config
    shooterConfiguration.CurrentLimits.StatorCurrentLimit = 50;
    shooterConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;
    shooterConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    m_Shooter.getConfigurator().apply(shooterConfiguration);
    

    //m_robotDrive = new DifferentialDrive(m_leftDriveMotor::setControl(DutyCycleOut leftOutput), m_rightDriveMotor::setControl);
    j_driver = new Joystick(0);
    j_operator = new Joystick(1);

    //SendableRegistry.addChild(m_robotDrive, m_leftMotor);
    //SendableRegistry.addChild(m_robotDrive, m_rightMotor);
  }

  @Override
  public void teleopPeriodic() {

    //Drivetrain logic

    double leftOutput = j_driver.getRawAxis(driverLeftAxis);
    //leftOutput = leftOutput*leftOutput;
    leftOutput = leftOutput*(1-j_driver.getRawAxis(driverSplitAxis));

    double rightOutput = j_driver.getRawAxis(driverRightAxis);
    //rightOutput = rightOutput*rightOutput;
    rightOutput = rightOutput*(1-j_driver.getRawAxis(driverSplitAxis));



    m_leftDriveMotor.setControl(new DutyCycleOut(leftOutput));
    m_leftDriveMotor2.setControl(new DutyCycleOut(leftOutput));
    m_rightDriveMotor.setControl(new DutyCycleOut(rightOutput));
    m_rightDriveMotor2.setControl(new DutyCycleOut(rightOutput));

    //Operator logic


    boolean shooterRun = false;
    boolean intakeRun = false;
    boolean intakeDeploy = false;

    intakeDeploy = j_operator.getRawButton(operatorIntakeRun) ? true : intakeDeploy;
    intakeRun = j_operator.getRawButton(operatorIntakeRun) ? true : intakeRun;
    intakeRun = j_operator.getRawButton(operatorShooterRun) ? true : intakeRun;

    shooterRun = j_operator.getRawButton(operatorShooterRun) ? true : shooterRun;
  


    m_Shooter.setControl(new DutyCycleOut(shooterRun ? c_shootPower : 0));
    m_Intake.setControl(new DutyCycleOut(intakeRun ? c_intakePower : 0));
    m_IntakeDeploy.set(intakeDeploy ? c_intakeDeployPower : 0);


  }
}
