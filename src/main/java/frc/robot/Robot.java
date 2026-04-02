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
//import com.revrobotics.PersistMode;
//import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.cameraserver.CameraServer;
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

  //Start Camera server for FPV cam
  //private final Camera cam_FPV;


  //Controls Mapping
  private final int driverLeftAxis = 1; //Left stick Y axis drive left side
  private final int driverRightAxis = 5; //Right stick Y axis drive right side

  private final int driverSplitAxis = 2; //Left trigger for driveline sensitivity splitter


  private final int operatorIntakeRun = 1; // A-button run intake
  private final int operatorShooterRun = 6; //Right bumper run shooter
  private final int operatorIntakeReturn = 2; //B-button return intake
  private final int operatorIntakeBurp = 4; //Y-button to burp intake


  //Constants
  private final double c_shootPower = 0.7;
  private final double c_intakeDeployPower = 0.6;
  private final double c_intakeRunPower = 1;
  private final double c_intakeBurpPower = -1;
  private final double c_indexPower = 0.7;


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

  //Indexer Initialization
  private final TalonFX m_Indexer = new TalonFX(9);
  private TalonFXConfiguration indexerConfiguration = new TalonFXConfiguration();


  //Intake Initialization
  private final TalonFX m_Intake = new TalonFX(6);
  private TalonFXConfiguration intakeConfiguration = new TalonFXConfiguration();

  private final SparkMax m_IntakeDeploy = new SparkMax(7, MotorType.kBrushless);
  private SparkMaxConfig intakeDeployConfig = new SparkMaxConfig();


  /** Called once at the beginning of the robot program. */
  public Robot() {
    //Left Drive config
    leftDriveMotorConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    leftDriveMotorConfiguration.CurrentLimits.StatorCurrentLimit = 100; //torque limiting - should be safe up to 120A - capped at 100 for better thermals
    leftDriveMotorConfiguration.CurrentLimits.StatorCurrentLimitEnable = true; //require stator current limit to be enforced
    leftDriveMotorConfiguration.MotorOutput.DutyCycleNeutralDeadband = 0.1; // 10% deadband to avoid near-stall operation
    m_leftDriveMotor.getConfigurator().apply(leftDriveMotorConfiguration);//push to motor
    m_leftDriveMotor2.getConfigurator().apply(leftDriveMotorConfiguration);//push to motor


    //Right Drive config
    //Copies all common configs from left side
    rightDriveMotorConfiguration = leftDriveMotorConfiguration;
    //Switches inversion
    rightDriveMotorConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    m_rightDriveMotor.getConfigurator().apply(rightDriveMotorConfiguration);//push to motor
    m_rightDriveMotor2.getConfigurator().apply(rightDriveMotorConfiguration);//push to motor

    //Intake Motor Config
    intakeConfiguration.CurrentLimits.StatorCurrentLimit = 65; //set to 55 - want the intake to stall before it slips, to avoid game piece damage
    intakeConfiguration.CurrentLimits.StatorCurrentLimitEnable = true; //enforce torque limiting
  
    m_Intake.getConfigurator().apply(intakeConfiguration); //push to motor

    //Intake Deploy Config
    intakeDeployConfig.smartCurrentLimit(8); //sustained current limit for neo550 - motor burns out at 12A
    intakeDeployConfig.secondaryCurrentLimit(10); //surge current limit for neo550 - motor burns out at 12A
    //TODO : intake deploy config commented out due to crash when pushing config - suspect command executes before Spark finishes booting
    //m_IntakeDeploy.configure(intakeDeployConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);


    //Shooter Config
    shooterConfiguration.CurrentLimits.StatorCurrentLimit = 50; //set to 50 for power management - want shooter to spool quickly but don't want it to chug power on inrush
    shooterConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;//enforce torque limiting
    shooterConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    //push to motor
    m_Shooter.getConfigurator().apply(shooterConfiguration); //push to motor

    //Indexer Config
    indexerConfiguration.CurrentLimits.StatorCurrentLimit = 120; //set to 120 for max performance - indexer needs the torque to start under load - max safe sustained stator current for Kraken x60 120A
    indexerConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;//enforce torque limiting
    indexerConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    //push to motor
    //TODO: commented until indexer install is complete
    //m_Indexer.getConfigurator().apply(indexerConfiguration);

    //m_robotDrive = new DifferentialDrive(m_leftDriveMotor::setControl(DutyCycleOut leftOutput), m_rightDriveMotor::setControl);
    j_driver = new Joystick(0);
    j_operator = new Joystick(1);

    //cam_FPV = new Camera();
    //Pipes FPV USB Camera feed to Dashboard
    CameraServer.startAutomaticCapture(0);
    

    //SendableRegistry.addChild(m_robotDrive, m_leftMotor);
    //SendableRegistry.addChild(m_robotDrive, m_rightMotor);
  }

  @Override
  public void teleopPeriodic() {

    //Drivetrain logic
    //joystick get
    double leftOutput = j_driver.getRawAxis(driverLeftAxis);
    //Splitter factoring - scaales sensitivity down to 10% at full depression of trigger
    leftOutput = leftOutput*(1-(j_driver.getRawAxis(driverSplitAxis)*0.9));

    //joystick get
    double rightOutput = j_driver.getRawAxis(driverRightAxis);
    //Splitter factoring - scales sensitivity down to 10% at full depression of trigger
    rightOutput = rightOutput*(1-(j_driver.getRawAxis(driverSplitAxis)*0.9));


    //push logical states to motors
    m_leftDriveMotor.setControl(new DutyCycleOut(leftOutput));
    m_leftDriveMotor2.setControl(new DutyCycleOut(leftOutput));
    m_rightDriveMotor.setControl(new DutyCycleOut(rightOutput));
    m_rightDriveMotor2.setControl(new DutyCycleOut(rightOutput));





    //Operator logic
    boolean shooterRun = false;
    boolean intakeRun = false;
    boolean intakeDeploy = false;
    boolean intakeReturn = false; 
    boolean intakeBurp = false;
    boolean indexerRun = false;

    double intakeDeployPower = 0;
    double intakePower = 0;
    double indexPower = 0;


    
    
    //shooter spindle run logic
    shooterRun = j_operator.getRawButton(operatorShooterRun) ? true : shooterRun;
  
    //intake spindle run logic
    intakeRun = j_operator.getRawButton(operatorIntakeRun) ? true : intakeRun;
    intakeRun = shooterRun ? true : intakeRun; //force intake running when shooter running
    intakeRun = j_operator.getRawButton(operatorIntakeBurp) ? true : intakeRun;
    intakeBurp = j_operator.getRawButton(operatorIntakeBurp) ? true : intakeBurp;


    //intake burp logic - reverse motor direction when burping
    intakePower = intakeRun ? c_intakeRunPower : intakePower;
    intakePower = intakeBurp ? c_intakeBurpPower : intakePower;


    //indexer run logic
    indexerRun = shooterRun ? true : indexerRun;
    indexerRun = intakeBurp ? true : indexerRun;

    //indexer burp logic - reverse motor direction when burping
    indexPower = indexerRun ? c_indexPower : indexPower;
    indexPower = intakeBurp ? -c_indexPower : indexPower;


    //intake deploy/return logic
    intakeReturn = j_operator.getRawButton(operatorIntakeReturn) ? true : intakeReturn;
    intakeDeploy = j_operator.getRawButton(operatorIntakeRun) ? true : intakeDeploy;
    intakeDeploy = shooterRun ? true : intakeDeploy; // force intake downforce when shooter running
    //intake deploy/return power setter
    intakeDeployPower = intakeDeploy ? c_intakeDeployPower : intakeDeployPower;
    intakeDeployPower = intakeReturn ? -c_intakeDeployPower : intakeDeployPower; //reverse intake when retracting


    //push logical states to motors
    m_Shooter.setControl(new DutyCycleOut(shooterRun ? c_shootPower : 0));
    m_Intake.setControl(new DutyCycleOut(intakeRun ? intakePower : 0));
    m_IntakeDeploy.set(intakeDeployPower);
    //TODO: commented out until indexer install is complete
    //m_Indexer.setControl(new DutyCycleOut(indexerRun ? indexPower : 0));


  }
}
