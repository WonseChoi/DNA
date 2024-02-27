// I thought that two maightyzap motor were located in the gripper
// But operating process is different between two motor
// grasping motor is operated through PWM signal and tilting motor is operated with the arduino header of mightyzap

/*
 * rosserial Servo Control Example
 *
 * This sketch demonstrates the control of hobby R/C servos
 * using ROS and the arduiono
 * 
 * For the full tutorial write up, visit
 * www.ros.org/wiki/rosserial_arduino_demos
 *
 * For more information on the Arduino Servo Library
 * Checkout :
 * http://www.arduino.cc/en/Reference/Servo
 */

#if (ARDUINO >= 100)
#include <Arduino.h>
#else
#include <WProgram.h>
#endif

#include <Servo.h> 
#include <ros.h>
#include <rec_gripper_rgmc/finger_grasping_cmd.h>

ros::NodeHandle nh;

#define ID_NUM 1
Servo servo;
int servo_val;
int Relaypin = 3;

// data1 : grasping_width
// data2 : suction on/off

void finger_grasping_cmd_Callback( const rec_gripper_rgmc::finger_grasping_cmd& cmd_msg){
  Serial.println("receive");
  
  if(cmd_msg.grasping_width > 2100)
  {
    servo_val = 2100;
  }
  else if(cmd_msg.grasping_width < 900)
  {
    servo_val = 900;
  }
  else
  {
    servo_val = cmd_msg.grasping_width;
  }
  servo.writeMicroseconds(servo_val); //set servo angle, should be from 0-180  

  if(cmd_msg.suction_operating == 0)
  {
    Serial.println(cmd_msg.suction_operating);
    digitalWrite(Relaypin,HIGH);    // 1채널 릴레이 OFF
  }
  else if(cmd_msg.suction_operating == 1) // ON
  {
    Serial.println(cmd_msg.suction_operating);
    digitalWrite(Relaypin,LOW);     // 1채널 릴레이 ON
  }
  else
  {
  }
}

ros::Subscriber<rec_gripper_rgmc::finger_grasping_cmd>sub("finger_grasping_command", finger_grasping_cmd_Callback);

void setup(){

  nh.initNode();
  nh.subscribe(sub);
  Serial.begin(57600);
  
  servo.attach(10); //attach it to pin 10
  servo.writeMicroseconds(1000);

//  pinMode(13,OUTPUT);
//  digitalWrite(13,HIGH);
  pinMode(Relaypin,OUTPUT);
  digitalWrite(Relaypin,LOW);
}

void loop(){
  nh.spinOnce();
  Serial.println(servo_val);
  delay(1);
}
