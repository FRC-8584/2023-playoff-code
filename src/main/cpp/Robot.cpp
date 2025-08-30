// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.h"

#include <fmt/core.h>
#include <frc/smartdashboard/SmartDashboard.h>


#include <math.h>

double bounding(double value){
  if(value>1)
  {
    return 1;
  }
  else if(value<-1)
  {
    return -1;
  }
  return value;
}
double retouch(double value){
  if(fabs(value)<0.075)
  {
    return 0;
  }
  else
  {
    return value;
  }
}

void Robot::RobotInit() {
  comp.Disable();
  lf.Set(0);
  lr.Set(0);
  rf.Set(0);
  rr.Set(0);

  red_arm.Set(ControlMode::PercentOutput,0);
  red_intake.Set(ControlMode::PercentOutput,0);
  m_chooser.SetDefaultOption(kAutoNameDefault, kAutoNameDefault);
  m_chooser.AddOption(kAutoNameCustom, kAutoNameCustom);

  frc::SmartDashboard::PutData("Auto Modes", &m_chooser);

  cam1 = frc::CameraServer::StartAutomaticCapture(0);
  cam2 = frc::CameraServer::StartAutomaticCapture(1);

}

/**
 * This function is called every 20 ms, no matter the mode. Use
 * this for items like diagnostics that you want ran during disabled,
 * autonomous, teleoperated and test.
 *
 * <p> This runs after the mode specific periodic functions, but before
 * LiveWindow and SmartDashboard integrated updating.
 */
void Robot::RobotPeriodic() {}

/**
 * This autonomous (along with the chooser code above) shows how to select
 * between different autonomous modes using the dashboard. The sendable chooser
 * code works with the Java SmartDashboard. If you prefer the LabVIEW Dashboard,
 * remove all of the chooser code and uncomment the GetString line to get the
 * auto name from the text box below the Gyro.
 *
 * You can add additional auto modes by adding additional comparisons to the
 * if-else structure below with additional strings. If using the SendableChooser
 * make sure to add them to the chooser code above as well.
 */
void Robot::AutonomousInit() {
  m_autoSelected = m_chooser.GetSelected();
  // m_autoSelected = SmartDashboard::GetString("Auto Selector",
  //     kAutoNameDefault);
  fmt::print("Auto selected: {}\n", m_autoSelected);
  autotime = 450;
  if (m_autoSelected == kAutoNameCustom) {
    // Custom Auto goes here
  } else {
    // Default Auto goes here
  }
}

void Robot::AutonomousPeriodic() {
  if (m_autoSelected == kAutoNameCustom) {
    if(autotime>=150)
    {
      Neo_ratchet.Set(1*ratch_up_Max);
    }
    else
    {
      Neo_ratchet.Set(0);
    }
    if(autotime>=150&&autotime<250)
    {
      Neo_intake.Set(-0.4*intake_updown_Max);
    }
    else
    {
      Neo_intake.Set(0);
    }
    if(autotime>100&&autotime<150)
    {
      red_intake.Set(ControlMode::PercentOutput,1*intake_inout_Max);
    }
    else
    {
      red_intake.Set(ControlMode::PercentOutput,0);
    }
    if(autotime>0&&autotime<100)
    {
      lf.Set(0.4);
      lr.Set(0.4);
      rf.Set(-0.4);
      rr.Set(-0.4);
    }
    else
    {
      lf.Set(0);
      lr.Set(0);
      rf.Set(0);
      rr.Set(0);
    }
    
    autotime--;
  } else {
    // Default Auto goes here
    
    if(autotime>=150)
    {
      Neo_ratchet.Set(1*ratch_up_Max);
    }
    else
    {
      Neo_ratchet.Set(0);
    }
    if(autotime>=150&&autotime<250)
    {
      Neo_intake.Set(-0.4*intake_updown_Max);
    }
    else
    {
      Neo_intake.Set(0);
    }
    if(autotime>100&&autotime<150)
    {
      red_intake.Set(ControlMode::PercentOutput,1*intake_inout_Max);
    }
    else
    {
      red_intake.Set(ControlMode::PercentOutput,0);
    }
    if(autotime>0&&autotime<100)
    {
      lf.Set(0.4);
      lr.Set(0.4);
      rf.Set(-0.4);
      rr.Set(-0.4);
    }
    else
    {
      lf.Set(0);
      lr.Set(0);
      rf.Set(0);
      rr.Set(0);
    }
    


    autotime--;
  }
}

void Robot::TeleopInit() {
  // steer_offset = drivestick.GetRawAxis(0);
  // ahead_offset = drivestick.GetRawAxis(1);
  // ratchet_offset = drivestick.GetRawAxis(5);
  // intake_up_offset = drivestick.GetRawAxis(2);
  // intake_down_offset = drivestick.GetRawAxis(3);
  time = 1000;

  left_speed = 0;
  right_speed = 0;
}

void Robot::TeleopPeriodic() {//1s 50call
  
  double steer = retouch(drivestick.GetRawAxis(0));
  double ahead = retouch(drivestick.GetRawAxis(1));
  double ratchet = retouch(drivestick.GetRawAxis(5));
  bool intake_up = drivestick.GetRawButton(6);
  bool intake_down = drivestick.GetRawButton(5);  
  double arm_shrink = retouch(drivestick.GetRawAxis(2));
  double arm_stretch = retouch(drivestick.GetRawAxis(3));
  bool intake_out = drivestick.GetRawButton(1);
  bool intake_in = drivestick.GetRawButton(2);
  

  //氣壓 氣瓶
  if(drivestick.GetRawButton(3)||p_use>=250)//電磁閥用4s 充2s
  {
    
    if(!time||p_use>=250)
    {
      time = 200;
    }
    else
    {
      time = 150;
    }
    p_use = 0;
  }
  if(time>0)
  {
    time--;
    comp.EnableDigital();
  }
  if(time<=0)
  {
    comp.Disable();
  }


  //手臂抬放
  double ratch = -ratchet;
  if(ratch<0)
  {
    sol_ratchet.Set(On);
    p_use++;
    Neo_ratchet.Set(ratch*ratch_down_Max);
  }
  else if(ratch==0)
  {
    sol_ratchet.Set(Off);
    Neo_ratchet.Set(0);
  }
  else if(ratch>0)
  {
    sol_ratchet.Set(Off);
    Neo_ratchet.Set(ratch*ratch_up_Max);
  }


  //手臂伸縮
  double arm_move = arm_stretch - arm_shrink;
  if(arm_move>0)
  {
    sol_arm.Set(On);
    p_use++;
    red_arm.Set(ControlMode::PercentOutput, arm_move*stretch_Max);
  }
  else if(arm_move==0)
  {
    sol_arm.Set(Off);
    red_arm.Set(ControlMode::PercentOutput,0);
  }
  else if(arm_move<0)
  {
    sol_arm.Set(Off);
    red_arm.Set(ControlMode::PercentOutput,arm_move*shrink_Max);
  }

  // if(arm_move>0)
  // {
  //   p_use++;
  // }
  //   sol_arm.Set(arm_move<=0);
  //   red_arm.Set(ControlMode::PercentOutput,arm_move*shrink_Max);
 



  //intake抬放
  double intake_move = intake_up - intake_down;
  Neo_intake.Set(intake_move*intake_updown_Max);


  //intake in out
  double intake = intake_out - intake_in;
  red_intake.Set(ControlMode::PercentOutput,intake*intake_inout_Max);


  //底盤移動
  double left = ahead-turn*steer;
  double right = ahead+turn*steer;

  

  left = bounding(left);
  right = bounding(right);

  /*
  if(left_speed-left<0)
  {
    left_speed+=speed_up;
  }
  else if(left_speed-left>0)
  {
    left_speed-=slow_down;
  }

  if(right_speed-right<0)
  {
    right_speed+=speed_up;
  }
  else if(right_speed-right>0)
  {
    right_speed-=slow_down;
  }
  */
  if(left_speed-left<0)
  {
    left_speed+=slow_down;
  }
  else if(left_speed-left>0)
  {
    left_speed-=speed_up;
  }

  if(right_speed-right<0)
  {
    right_speed+=slow_down;
  }
  else if(right_speed-right>0)
  {
    right_speed-=speed_up;
  }
  
  double final_left_speed = left_speed;
  double final_right_speed = right_speed;

  final_left_speed*=m_Max;
  final_right_speed*=m_Max;

  lf.Set(final_left_speed);
  lr.Set(final_left_speed);
  rf.Set(-final_right_speed);
  rr.Set(-final_right_speed);

  //left*=m_Max;
  //right*=m_Max;
  //
  //lf.Set(left);
  //lr.Set(left);
  //rf.Set(-right);
  //rr.Set(-right);

}

void Robot::DisabledInit() {}

void Robot::DisabledPeriodic() {}

void Robot::TestInit() {}

void Robot::TestPeriodic() {}

void Robot::SimulationInit() {}

void Robot::SimulationPeriodic() {}

#ifndef RUNNING_FRC_TESTS
int main() {
  return frc::StartRobot<Robot>();
}
#endif