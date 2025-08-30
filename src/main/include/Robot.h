// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <string>

#include <frc/TimedRobot.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <ctre/Phoenix.h>

#include <frc/Joystick.h>

#include <rev/CANSparkMax.h>
#include <frc/Encoder.h>
#include <frc/Solenoid.h>
#include <frc/Compressor.h>
#include <math.h>
#include <frc/controller/PIDController.h>

#include <cameraserver/CameraServer.h>

class Robot : public frc::TimedRobot {
 public:
  void RobotInit() override;
  void RobotPeriodic() override;
  void AutonomousInit() override;
  void AutonomousPeriodic() override;
  void TeleopInit() override;
  void TeleopPeriodic() override;
  void DisabledInit() override;
  void DisabledPeriodic() override;
  void TestInit() override;
  void TestPeriodic() override;
  void SimulationInit() override;
  void SimulationPeriodic() override;

  frc::Encoder encoder{0 , 1};
  

  rev::CANSparkMax lf{1,rev::CANSparkMaxLowLevel::MotorType::kBrushed};
  rev::CANSparkMax lr{2,rev::CANSparkMaxLowLevel::MotorType::kBrushed};
  rev::CANSparkMax rf{3,rev::CANSparkMaxLowLevel::MotorType::kBrushed};
  rev::CANSparkMax rr{6,rev::CANSparkMaxLowLevel::MotorType::kBrushed};
  
  VictorSPX red_intake = {4};

  rev::CANSparkMax Neo_ratchet{7,rev::CANSparkMaxLowLevel::MotorType::kBrushless};
  rev::CANSparkMax Neo_intake{8,rev::CANSparkMaxLowLevel::MotorType::kBrushless};
  VictorSPX red_arm = {5};

  frc::Solenoid sol_ratchet{9,frc::PneumaticsModuleType::CTREPCM,6};
  frc::Solenoid sol_arm{9,frc::PneumaticsModuleType::CTREPCM,7};
  

  frc::Compressor comp{9,frc::PneumaticsModuleType::CTREPCM};

  frc::Joystick drivestick{0};

  cs::UsbCamera cam1;
  cs::UsbCamera cam2;
  
  double steer_offset;
  double ahead_offset;
  double ratchet_offset;
  double intake_up_offset;
  double intake_down_offset;

  double m_Max = 0.8;//底盤max
  double ratch_up_Max = 1.8;//棘輪max
  double ratch_down_Max = 1.5;
  double shrink_Max = 0.5;//縮max
  double stretch_Max = 0.3;//伸Max
  double intake_updown_Max = 0.5;//intake 抬放Max
  double intake_inout_Max = 1.0;//intake 吸吐Max

  int time = 500, p_use = 0;
  int autotime;
  double turn = 0.5;

  double speed_up = 0.02;
  double slow_down = 0.02;

  double left_speed, right_speed;

  

 private:
  frc::SendableChooser<std::string> m_chooser;
  const std::string kAutoNameDefault = "Default";
  const std::string kAutoNameCustom = "My Auto";
  std::string m_autoSelected;
  
};