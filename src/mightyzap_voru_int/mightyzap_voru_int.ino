#include <MightyZap.h>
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
//#include <MightyZap.h>/
#define ID_NUM 1
//#if (ARDUINO >= 100)
// #include <Arduino.h>
//#else
// #include <WProgram.h>
//#endif

#include <Servo.h> 
#include <ros.h>
// #include <std_msgs/UInt16.h>
// #include <std_msgs/Int16.h> 
#include <rec_gripper_rgmc/finger_grasping_cmd.h>
SoftwareSerial mySerial(2,1);

MightyZap m_zap(&mySerial,2,1);

ros::NodeHandle  nh;

Servo servo;
int servo_val;
int tilt;

int Relaypin = 3;

// data1 : grasping
// data2 : tilting
// data3 : suction on/off

void servo_cb( const rec_gripper_rgmc::finger_grasping_cmd& cmd_msg){
  Serial.println("receive");
  
  if(cmd_msg.grasp > 2100)
  {
    servo_val = 2100;
  }
  else if(cmd_msg.grasp < 900)
  {
    servo_val = 900;
  }
  else
  {
    servo_val = cmd_msg.grasp;
  }
  servo.writeMicroseconds(servo_val); //set servo angle, should be from 0-180  

  if(cmd_msg.tilt < 0)
  {
    tilt = 0;
  }
  else if(cmd_msg.tilt > 90)
  {
    tilt = 4095;
  }
  else
  {
    tilt = map(cmd_msg.tilt, 0 ,90, 0 ,4095);
  }
  m_zap.GoalPosition(ID_NUM, tilt);

  if(cmd_msg.suck == 0)
  {
    Serial.println(cmd_msg.suck);
    digitalWrite(Relaypin,HIGH);    // 1채널 릴레이 OFF
    // m_zap.GoalPosition(ID_NUM, 2000); //ID 0 MightZap moves to position 0
  }
  else if(cmd_msg.suck == 1) // ON
  {
    Serial.println(cmd_msg.suck);
    digitalWrite(Relaypin,LOW);     // 1채널 릴레이 ON
    m_zap.GoalPosition(ID_NUM, 1000); //ID 0 MightZap moves to position 0
  }
  else
  {
    
  }

  //digitalWrite(13, HIGH-digitalRead(13));  //toggle led  
}

ros::Subscriber<rec_gripper_rgmc::finger_grasping_cmd>sub("servo", servo_cb);

void setup(){

  //pinMode(13, OUTPUT);  // LED
  m_zap.begin(32); 

//  Serial.begin(57600);

  nh.initNode();
  nh.subscribe(sub);
  
  servo.attach(10); //attach it to pin 10
  servo.writeMicroseconds(1000);

  pinMode(13,OUTPUT);
  digitalWrite(13,HIGH);

  pinMode(Relaypin,OUTPUT);

  digitalWrite(Relaypin,LOW);
}

void loop(){
  nh.spinOnce();
  delay(1);
}
