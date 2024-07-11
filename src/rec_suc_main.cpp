/***************************************************************************
 *
 *  Copyright (C) 2009-2010  Moehwald GmbH B. Benner
 *                     2011  IgH Andreas Stewering-Bone
 *                     2012  Florian Pose <fp@igh-essen.com>
 *
 *  This file is part of the IgH EtherCAT master
 *
 *  The IgH EtherCAT Master is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU General Public License version 2, as
 *  published by the Free Software Foundation.
 *
 *  The IgH EtherCAT master is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
 *  Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License along
 *  with the IgH EtherCAT master. If not, see <http://www.gnu.org/licenses/>.
 *
 *  ---
 *
 *  The license mentioned above concerns the source code only. Using the
 *  EtherCAT technology and brand is only permitted in compliance with the
 *  industrial property and similar rights of Beckhoff Automation GmbH.
 * 
 * 	100당 0.425A [BL42 suction gripper 용]
 * 
 *  24 count per revolution
 * 	최대 3600 count
 * 
 * 	long double Kp[] = {7.2, 7.2, };
	long double Ki[] = {0.5, 0.5, };
	long double Kd[] = {0.6, 0.6, };
 *
 *****************************************************************************/
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <cmath>
#include <cctype>

#include <time.h>
#include <stdlib.h>
#include <termios.h>

#include <fstream>
#include <string>
#include <vector>
#include <sstream>
#include <istream>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>
#include <sys/mman.h>
#include <string.h>
#include <sys/time.h>
#include <iostream>
#include <unistd.h>
#include <math.h>

//Xenomai
#include <alchemy/task.h>
#include <alchemy/sem.h>
#include <alchemy/mutex.h>
#include <alchemy/timer.h>
#include <trank/rtdk.h>

//Eigen
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Eigen>
#include <eigen3/Eigen/Dense>


// ROS
#include <ros/ros.h>
#include "std_msgs/Int16.h"
#include "std_msgs/Int32.h"
#include "std_msgs/UInt8.h"
#include "rec_gripper_rgmc/suction_cmd.h"
#include "std_msgs/Float64.h"

//*****************Ethercat***************//
// EtherCAT Mater
#include "Elmo_EtherCAT.h"

//  trajectory_issac + yoon 
#include "yontrj.h"

// Force control
#include "rec_gripper_rgmc/ftsensorMsg.h"
#include "Yoon_force_control.h"
// #include "Yoon_filters.h"
float Fx;
float Fy;
float Fz;
float *pFx = &Fx;
float *pFy = &Fy;
float *pFz = &Fz;


int expectedWKC;
boolean needlf;
volatile int wkc;
boolean inOP;
uint8 currentgroup = 0;

//*****************Ethercat***************//

#define ms(x) (x*1000000)

#define PI 3.141592
#define TARGET_TIME 2000000000 //0.2s = 2*10^8 ns
#define ACC_TORQUE_PARAM 0.0384
#define SEC_TO_NANOSEC 1000000000
#define TORQUE_MODE 10
#define POSITION_MODE 05

/*****************************************************************************
 * Global variable
 ****************************************************************************/
using namespace Eigen;
RT_TASK my_task;
RT_TASK ecat_ch;

RT_TASK print_task;
static int run = 1;

// Ethercat Master Object
EthercatMaster ethercatMaster;

const unsigned int cycle_ns = 1000000; /* 1 ms */

// EtherCAT Data (in pulse)
int32_t 	ZeroPos[NUM_ELMO_DRIVER ] = {0,};
uint16_t	StatusWord[NUM_ELMO_DRIVER ] = {0,};
int32_t 	ActualPos[NUM_ELMO_DRIVER ] = {0,};
int32_t 	ActualVel[NUM_ELMO_DRIVER ] = {0,};
int32_t 	ActualTor[NUM_ELMO_DRIVER ] = {0,};
uint32_t	DataIn[NUM_ELMO_DRIVER ] = {0,};
uint32_t	DCLinkCircuitVoltage[NUM_ELMO_DRIVER ] = {0,};
int32_t		DigitalInputs[NUM_ELMO_DRIVER ] = {0,};
int16_t		AnalogInput1[NUM_ELMO_DRIVER ] = {0,};
int32_t		AuxiliaryPositionActualValue[NUM_ELMO_DRIVER ] = {0,};
int32_t		CurrentActualValue[NUM_ELMO_DRIVER ] = {0,};
			// fake_real_position[0] = ActualPos[0] - initializing_constant[0]; 

int32_t 	TargetPos[NUM_ELMO_DRIVER ] = {0,};
int32_t 	TargetVel[NUM_ELMO_DRIVER ] = {0,};
int32_t 	TargetTor[NUM_ELMO_DRIVER ] = {0,};
int32_t 	TargetTor4I[NUM_ELMO_DRIVER ] = {0,};  // TARGET TORQUE FOR INITIALIZING
uint32_t 	DataOut[NUM_ELMO_DRIVER ] = {0,};
uint8_t 	ModeOfOperation[NUM_ELMO_DRIVER ] = {0,};
uint16_t	MaxTorque[NUM_ELMO_DRIVER ] = {0,};
uint16_t	ControlWord[NUM_ELMO_DRIVER ] = {0,};
int32_t		DigitalOutputs[NUM_ELMO_DRIVER ] = {0,};

int32_t *pTargetTor=NULL;

// uint8_t     OutputByte0000[NUM_HMS_ANYBUS] = {1,}; //CAN DATA 1
// uint8_t     OutputByte0001[NUM_HMS_ANYBUS] = {3,}; //CAN DATA 2
// uint8_t     OutputByte0002[NUM_HMS_ANYBUS] = {0,}; //CAN DATA 3
// uint8_t     OutputByte0003[NUM_HMS_ANYBUS] = {0,}; //CAN DATA 4
// uint8_t     OutputByte0004[NUM_HMS_ANYBUS] = {0,}; //CAN DATA 5
// uint8_t     OutputByte0005[NUM_HMS_ANYBUS] = {0,}; //CAN DATA 6
// uint8_t     OutputByte0006[NUM_HMS_ANYBUS] = {0,}; //CAN DATA 7
// uint8_t     OutputByte0007[NUM_HMS_ANYBUS] = {0,}; //CAN DATA 8

uint8_t     InputByte0000[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0001[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0002[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0003[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0004[NUM_HMS_ANYBUS] = {0,}; // Data 1
uint8_t     InputByte0005[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0006[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0007[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0008[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0009[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0010[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0011[NUM_HMS_ANYBUS] = {0,}; 
uint8_t     InputByte0012[NUM_HMS_ANYBUS] = {0,}; // Data 2
uint8_t     InputByte0013[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0014[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0015[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0016[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0017[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0018[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0019[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0020[NUM_HMS_ANYBUS] = {0,}; // Data 3
uint8_t     InputByte0021[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0022[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0023[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0024[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0025[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0026[NUM_HMS_ANYBUS] = {0,};
uint8_t     InputByte0027[NUM_HMS_ANYBUS] = {0,};

//initializing

// single motor
int initializing_constant[NUM_ELMO_DRIVER ] = {0,};
int fake_real_position[NUM_ELMO_DRIVER ] = {0,};
int16_t IcrePos[NUM_ELMO_DRIVER ] = {0,};
int16_t angle_of_rotation = 0;

//Current Control

// single motor
int16_t target_Position[NUM_ELMO_DRIVER ] = {0,};
int16_t target_velocity4I[NUM_ELMO_DRIVER ] = {0};

double max_torque = 700;
float max_Position = 3100;

int16_t initializing_motor = 0;
int32_t selected_actuator_num_current = 3;
int16_t init_stop_motor = 0;

// single motor
double error[NUM_ELMO_DRIVER ] = {0,}; // error값이란 설정값과 출력값의 편차를 말합니다.
double errorPrevious[NUM_ELMO_DRIVER ] = {0,}; //전에 error값을 기억해둡니다.
double errorPrevious_tmp[NUM_ELMO_DRIVER ] = {0,};

double error4I[NUM_ELMO_DRIVER ] = {0,}; // error값이란 설정값과 출력값의 편차를 말합니다.
double errorPrevious4I[NUM_ELMO_DRIVER ] = {0,}; //전에 error값을 기억해둡니다.

// sinlge motor
float Kp[NUM_ELMO_DRIVER ] = {25, }; 
float Ki[NUM_ELMO_DRIVER ] = {0.16, };
float Kd[NUM_ELMO_DRIVER ] = {1.11, };
double PControl[NUM_ELMO_DRIVER ] = {0,};
double IControl[NUM_ELMO_DRIVER ] = {0,};
double DControl[NUM_ELMO_DRIVER ] = {0,}; // 비례, 적분, 미분 제어항의 결과 값입니다.

int callflag_A = 0;
int callflag_L = 0;
int callflag_M = 0;

int cm_mode = 0;
int cm_length =0;
int cm_angle=0;
int cm_check =0;

int cm_flag_1 = 0;

int prev_length =0;
int prev_angle = 0;
int prev_v = 0;

// single motor
float Kp4I[NUM_ELMO_DRIVER ] = {0.53,};
float Ki4I[NUM_ELMO_DRIVER ] = {0.002, };
float Kd4I[NUM_ELMO_DRIVER ] = {0.015, };

float PControl4I[NUM_ELMO_DRIVER ] = {0, };
float IControl4I[NUM_ELMO_DRIVER ] = {0, };
float DControl4I[NUM_ELMO_DRIVER ] = {0, };

double* pPC = NULL;
double* pIC = NULL;
double* pDC = NULL;

int32_t target_torque[NUM_ELMO_DRIVER] = {0,};	
int32_t target_pos[NUM_ELMO_DRIVER] = {0,};

int target_torque4I[NUM_ELMO_DRIVER] = {0,};	

//variable set for trajectory
yoon_indy7_traj::Y_indy7_movj J_traj_m1;
Yoon_force_control Force_1D_control;
// Yoon_filters Filtering_enc;
double ft_output_cnt;
int ft_init_flag = 0;
int ft_weight_flag =0;
double pr_cnt =  0.0;
double Fz_init = 0.0;
double SW_forceM;
double SW_forceD;
double SW_forceK;
int return_flag = 0;
int request_flag = 0;


int f_pos[] = {0,};
int prev_f_pos[] = {0,};
int c_pos[] = {0,};
int init_flag = 0;
int vel_init_flag = 0;
int start_init_flag=0;


double jtraj_init_an[NUM_ELMO_DRIVER]={0,};
double jtraj_final_an[NUM_ELMO_DRIVER]={0,};
double jtraj_out_th[NUM_ELMO_DRIVER] = {0,};
int jtraj_counter[NUM_ELMO_DRIVER] = {0,};

// single motor
int jtraj_active[NUM_ELMO_DRIVER]={0,}; // 1 is actived

double err_pos[NUM_ELMO_DRIVER] = {0,};
double prev_err_pos[NUM_ELMO_DRIVER] = {0,};


/*================Jogging Parameter===============*/

// Function Prototypes

void my_task_proc(void* arg);

void print_run(void *arg);
void signal_handler(int sig);

void current_control(int actuator_index, int angle_index);

void constraint_control();
void all_stop();

void position_trj_pid(int axis, int t_pos);
void position_trj_pid_admit(int axis, int t_pos);
void suction_trj_length(int length); //output: f_pos [0];
void suction_operation(int op_mode); //output: torque
void initialization();
void initialization_vel();
// float enc_filtering(int present_enc);
FILE *isData1, *isData2, *isData3, *isData4;
FILE *isData_Fz, *isData_xc, *isData_error, *isData_Torque, *isData_pr_cnt , *isData_vel;
FILE *isData_PControl, *isData_IControl, *isData_DControl;
FILE *isData_ft_output_cnt;

// ros::NodeHandle nh;

// ros::Publisher suction_command_return_pub = nh.advertise<rec_gripper_rgmc::suction_cmd>("suction_return_cmd", 100);

// rec_gripper_rgmc::suction_cmd *suction_return_cmd_msg;		

// void position_control(int axis, int target_p);

/*****************************************************************************
 * ROS Node Class
 ****************************************************************************/
class RosNodeClass
{
	public:
		RosNodeClass(){		
			sub_initializing = nh.subscribe("initializing", 10, &RosNodeClass::initializingCallback, this);
			//sub_current_select_motor = nh.subscribe("motor_num_current", 10, &RosNodeClass::selectMotorCurrentCallback, this);
			//sub_target_Position = nh.subscribe("target_Position", 10, &RosNodeClass::currentControlCallback, this);
			//sub_angle_of_rotation = nh.subscribe("angle_of_rotation", 10, &RosNodeClass::angleofrotationCallback, this);
			suction_command_sub = nh.subscribe("suction_command", 10, &RosNodeClass::suction_cmd_Callback, this);
			ftsensor_sub = nh.subscribe("ftsensor", 5, &RosNodeClass::ftsensor_Callback, this);
			// suction_command_done_pub = nh.advertise<std_msgs::Int16>("suction_cmd_done", 100, this);
			// suction_command_return_pub = nh.advertise<rec_gripper_rgmc::suction_cmd>("suction_cmd_return", 100);
			suction_command_return_pub = nh.advertise<rec_gripper_rgmc::suction_cmd>("suction_return_cmd", 10);
			suction_length_return_pub = nh.advertise<std_msgs::Int16>("current_suction_length", 10);
			request_suction_length_sub = nh.subscribe("request_suction_length", 10, &RosNodeClass::request_suction_length_callback, this);

		}
		
		rec_gripper_rgmc::suction_cmd suction_return_cmd_msg;
    	std_msgs::Int16 suction_length_return_msg;

		void initializingCallback(const std_msgs::Int16& msg){
			std::cout << "initializing mode selected\n";  
			fprintf(isData1, "\n initializing mode selected\n");  
			initializing_motor = msg.data;
			// cm_mode =  msg.data;	// msg->data ::ConstPtr
		}

		void suction_cmd_Callback(const rec_gripper_rgmc::suction_cmd::ConstPtr &msg)
		{
			cm_mode= msg->mode;
			cm_length = msg->length;
			cm_angle = msg->angle;
			cm_check = msg->check;
			fprintf(isData1, "cm_mode: %d \t cm_length: %d \n", cm_mode, cm_length);
			return_flag = 0;
		}

		void ftsensor_Callback(const rec_gripper_rgmc::ftsensorMsg::ConstPtr &msg)
		{
			Fx = msg->Fx;
			Fy = msg->Fy;
			Fz = msg->Fz;

			pFx = &Fx;
			pFy = &Fy;
			pFz = &Fz;
			
			// rt_printf("Fx: %f \t Fy: %f \t Fz: %f \n", Fx, Fy, Fz);
		}
		void request_suction_length_callback(const std_msgs::UInt8 &msg)
		{
			std::cout << "request_suction_length_callback\n";  

			request_flag = msg.data;
		}

		ros::Publisher suction_command_return_pub;
		ros::Publisher suction_length_return_pub;

	private: 
		ros::NodeHandle nh;

		ros::Subscriber sub_current_select_motor;
		ros::Subscriber sub_target_Position;
		ros::Subscriber sub_initializing;
		ros::Subscriber sub_angle_of_rotation;
		ros::Subscriber suction_command_sub;
		ros::Subscriber ftsensor_sub;
		ros::Subscriber request_suction_length_sub;
		
};

/*****************************************************************************
 * Realtime task
 ****************************************************************************/
void my_task_proc(void *arg)
{

	// Xenomai
	unsigned int cycle_counter = 0;
	RTIME start_time;

	RTIME now;
	RTIME previous;

	rt_task_set_periodic(NULL, TM_NOW, (int)ms(1)); // ns

	RosNodeClass RosNodepub;
	ros::Rate rate(1); // ROS Rate at 5Hz

	// Xenomai Loop Start
	start_time = rt_timer_read();
	int i = 0;

	while (run)
	{
		rt_task_wait_period(NULL);

		cycle_counter++;

		// receive EtherCAT frames
		if (!run)
		{
			break;
		}
		previous = now;
		now = rt_timer_read();

		// Ethercat process

		wkc = ethercatMaster.processTxDomain();

		ethercatMaster.readBuffer(STATUS_WORD, StatusWord);
		ethercatMaster.readBuffer(POSITION_ACTUAL_VALUE, ActualPos);
		ethercatMaster.readBuffer(VELOCITY_ACTUAL_VALUE, ActualVel);
		ethercatMaster.readBuffer(TORQUE_ACTUAL_VALUE, ActualTor);
		ethercatMaster.readBuffer(DC_LINK_CIRCUIT_VOLTAGE, DCLinkCircuitVoltage);
		ethercatMaster.readBuffer(DIGITAL_INPUTS, DigitalInputs);
		ethercatMaster.readBuffer(ANALOG_INPUT_1, AnalogInput1);
		ethercatMaster.readBuffer(AUXILIARY_POSITION_ACTUAL_VALUE, AuxiliaryPositionActualValue);
		ethercatMaster.readBuffer(CURRENT_ACTUAL_VALUE, CurrentActualValue);
		if (wkc >= expectedWKC)
		{
			// auto Filtered_enc = enc_filtering(ActualPos[0]);
			// fake_real_position[0] = Filtered_enc - initializing_constant[0];
			fake_real_position[0] = ActualPos[0] - initializing_constant[0];

			// IcrePos[0] = Filtered_enc - initializing_constant[0];
			IcrePos[0] = ActualPos[0] - initializing_constant[0];

			suction_operation(cm_mode);

			if (abs(fake_real_position[0] - f_pos[0]) < 20 && return_flag == 0)
			{
				// RosNodepub.suction_return_cmd_msg.check = 1;
				// RosNodepub.suction_return_cmd_msg.length = fake_real_position[0]/12;
				// RosNodepub.suction_command_return_pub.publish(RosNodepub.suction_return_cmd_msg);
				
				// &suction_return_cmd_msg.check = (int16_t)1;
				// RosNodepub.suction_length_return_msg.data = fake_real_position[0]/12;
				// RosNodepub.suction_length_return_pub.publish(RosNodepub.suction_length_return_msg);

				return_flag = 1;
			}
			if (request_flag == 1)
			{
				RosNodepub.suction_return_cmd_msg.check = 1;
				RosNodepub.suction_return_cmd_msg.length = fake_real_position[0]/12;
				printf("fake_real_position[0]/12 : %d\n", fake_real_position[0]);
				RosNodepub.suction_command_return_pub.publish(RosNodepub.suction_return_cmd_msg);

				// RosNodepub.suction_length_return_msg.data = fake_real_position[0]/12;
				// RosNodepub.suction_length_return_pub.publish(RosNodepub.suction_length_return_msg);
				request_flag = 0;
			}

			if (cm_mode != 111)
			{
				if (fake_real_position[0] < -5)
				{
					TargetTor[0] = 0;
					printf("***************************");
				}
				if (fake_real_position[0] > 205*12)
				{
					TargetTor[0] = -400;
					printf("###########################");

					if (fake_real_position[0] < 100*12)
					{
						TargetTor[0] = 0;
					}
				}
			}

		}

		needlf = TRUE;
		ethercatMaster.writeBuffer(TARGET_TORQUE, TargetTor); //(const int EntryID, void* data)
		ethercatMaster.processRxDomain();

		if (start_init_flag == 0)
		{
			initialization();
			start_init_flag = 1;
		}
		// if (ros::ok()) {
		// rate.sleep();
    	// }
		ros::spinOnce();
	}
}

void print_run(void *arg)
{
	RTIME now, previous = 0;
	unsigned long itime = 0, step;
	long stick = 0;
	int count = 0;
	unsigned int NumSlaves = 0, masterState = 0, slaveState = 0;

	pTargetTor = &TargetTor[0];

	rt_task_set_periodic(NULL, TM_NOW, (int)ms(250));
	// rt_task_set_periodic(NULL, TM_NOW, (int)ms(1000));

	while (1)
	{
		if (++count == 10)
		{
			++stick;
			count = 0;
		}
		if (1)
		{
			now = rt_timer_read();
			step = (unsigned long)(now - previous) / 1000000;
			itime += step;
			previous = now;

			for (int i = 0; i < NUM_ELMO_DRIVER; i++)
			{
				rt_printf("\n\e[32;1m \t [Slave %d] \t PID value: %d \t {init_flag: %d} \e[0m", i, ActualTor[i], init_flag); // AuxiliaryPositionActualValue[i]
				rt_printf("\n\e[32;1m \t current: %d \t error: %f \t errorprevious(ActualVel) %d \t \e[0m", CurrentActualValue[i], error[i], ActualVel[i]);
				rt_printf("\n\e[34;1m \t ActualPos: %d \t {init_const %d} \t [Fake_real_position: %d] \e[0m", ActualPos[i], initializing_constant[i], fake_real_position[i]);
				rt_printf("\n\e[31;1m \t mode_num: %d \t <targetPos: %d>  \e[0m", cm_mode, target_Position[i]);
				rt_printf("\n\e[32;1m \t error: %f \t PControl: %f \t IControl: %f \t DControl: %f \e[0m", error[i], PControl[i], IControl[i], DControl[i]);
				rt_printf("\n\e[32;1m \t pTargetTor: %f \t Force_1D_control.xc: %f\e[0m", *pTargetTor, Force_1D_control.xc);
				rt_printf("\n\e[32;1m \t return_flag: %d \t request_flag: %d \t ft_init_flag: %d \e[0m",return_flag, request_flag, ft_init_flag);
				// rt_printf("\n\e[32;1m \t testnum: %d prev_fpos0: %d fpos0: %d \e[0m" ,  cm_flag_1,prev_f_pos[0],f_pos[0]);
				// rt_printf("\n\e[32;1m \t AnalogInput1[0]: %d \t DigitalInputs[0]: %d", AnalogInput1[0], DigitalInputs[0]);
				// rt_printf("\n\e[32;1m \t AnalogInput1[1]: %d \t DigitalInputs[1]: %d", AnalogInput1[1], DigitalInputs[1]);
				// rt_printf("\n\e[32;1m \t AnalogInput1[2]: %d \t DigitalInputs[2]: %d", AnalogInput1[2], DigitalInputs[2]);
				rt_printf("\n");

				// fprintf(isData1, "\n f_pos: %d \t prev_f_pos %d \t cm_flag_1: %d \n", f_pos[0], prev_f_pos[0], cm_flag_1);
				// AnalogInput1[0]

				fprintf(isData1, "\n\t [Slave %d] \t PID value: %d \t {targetPos: %d}", i, ActualTor[i], target_Position[i]); // AuxiliaryPositionActualValue[i]
				fprintf(isData1, "\n\t current: %d \t error: %f \t errorprevious(ActualVel) %d", CurrentActualValue[i], error[i], ActualVel[i]);
				fprintf(isData1, "\n\t ActualPos: %d \t {init_const %d} \t [Fake_real_position: %d]", ActualPos[i], initializing_constant[i], fake_real_position[i]);
				fprintf(isData1, "\n\t mode_num %d \t init_flag %d ", cm_mode, init_flag);
				fprintf(isData1, "\n\t error %f \t PControl %f \t IControl %f \t DControl %f", error[i], PControl[i], IControl[i], DControl[i]);
				fprintf(isData1, "\n\t testnum %d prev_fpos0 %d fpos0 %d ", cm_flag_1,prev_f_pos[0],f_pos[0]);
				fprintf(isData1, "\n\t pTargetTor %d Force_1D_control.xc %f", *pTargetTor, Force_1D_control.xc);
				fprintf(isData1, "\n\t AnalogInput1[0]: %d", AnalogInput1[0]);
				fprintf(isData1, "\n");

			}

			rt_printf("\n");
		}

		rt_task_wait_period(NULL); // wait for next cycle
	}
}

/****************************************************************************
 * Signal handler
 ***************************************************************************/

void signal_handler(int sig)
{
	rt_task_delete(&my_task);
	rt_task_delete(&ecat_ch);
	rt_task_delete(&print_task);

	exit(true); // if this line doesn't exist ctrl+c doesn't work
    run = 0;
}

void all_stop()
{
	printf("all_stop selected");
	TargetTor[0] = 1;
	init_flag = 0;
}

void suction_trj_length(int length)
{
	int maximum_length = 200;
	int minimum_length = -60;

	// printf("-----------------length: %d", length);

	if (length < minimum_length || length > maximum_length)
	{
		TargetTor[0] = 0;
	}
	else
	{
		// if(prev_length == length)
		// {
		// 	m_flag =1;
		// } // not used....?

		// else
		// {
		f_pos[0] = length * 12; //-> 1rev 24cnt but 2x moving 
		// 240409 120cnt???
		// prev_length = length; // why use this?
		// }
	}
}

void initialization()
{
	printf("initializing mode selected");

	// f_pos[0] = 0;
	// prev_f_pos[0] = 0;
	// if (init_flag == 0)
	// {
		// PControl4I[0] = 0;
		// IControl4I[0] = 0;
		// DControl4I[0] = 0;
		// // 비례, 적분, 미분 제어항의 결과 값입니다.
		// // it might be the code when the switch was existed
		// /*if (AnalogInput1[0] < 150){
		// 	target_velocity4I[0] = -1150;  //-1930
		// }
		// else if (AnalogInput1[0] > 150){
		// 	target_velocity4I[0] = 0;  //-1930
		// 	TargetTor[0] = 0;
		// }*/
		// target_velocity4I[0] = 0; // what is this?
		// // if(AnalogInput1[0]< 150 && AnalogInput1[1]< 150){
		// error4I[0] = target_velocity4I[0] - ActualVel[0];
		// PControl4I[0] = Kp4I[0] * error4I[0]; // 비례항 입니다.
		// IControl4I[0] += Ki4I[0] * error4I[0] * 0.001; // 적분항 입니다.
		// DControl4I[0] = Kd4I[0] * (error4I[0] - errorPrevious4I[0]) / 0.001; // 미분항입니다.
		// target_torque4I[0] = int(PControl4I[0] + IControl4I[0] + DControl4I[0]); // P, I, D 결과값을 더해줍니다.
		// errorPrevious4I[0] = error4I[0];										 // 이전 에러값를 기억합니다.
		// TargetTor[0] = target_torque4I[0];
		// if(AnalogInput1[0]> 150){

	TargetTor[0] = 10;
	// target_Position[0] = 1;
	// target_velocity4I[0] = 1;
	initializing_constant[0] = ActualPos[0];
	fake_real_position[0] = ActualPos[0] - initializing_constant[0];

	// printf("initializing_constant: %d \t ActualPos: %d \t fake_real_position: %d", initializing_constant[0], ActualPos[0], fake_real_position[0]);
	init_flag = 1;
		// }
		// if (TargetTor[0] > 400)
		// {
		// 	TargetTor[0] = 400;
		// }
		// else if (TargetTor[0] < -400)
		// {
		// 	TargetTor[0] = -400;
		// }
	// }
	cm_check = 0;

	// else
	// {
	// 	TargetTor[0] = 10;
	// 	init_flag = 1;
	// }
}
void initialization_vel()
{
	printf("velocity based initializing mode selected");
	
	// f_pos[0] = 0;
	// prev_f_pos[0] = 0;
	if (vel_init_flag == 0)
	{
		PControl4I[0] = 1;
		IControl4I[0] = 0;
		DControl4I[0] = 0;
		// 비례, 적분, 미분 제어항의 결과 값입니다.
		// it might be the code when the switch was existed
		/*if (Arget_velocity4I[0] = -150;  //-1930
		}
		else if (AnalogInput1[0] > 150){
			targnalogInput1[0] < 150){
			taet_velocity4I[0] = 0;  //-1930
			TargetTor[0] = 0;
		}*/
		target_velocity4I[0] = -20; // what is this?
		// // if(AnalogInput1[0]< 150 && AnalogInput1[1]< 150){
		error4I[0] = target_velocity4I[0] - ActualVel[0];
		PControl4I[0] = Kp4I[0] * error4I[0]; // 비례항 입니다.
		IControl4I[0] += Ki4I[0] * error4I[0] * 0.001; // 적분항 입니다.
		DControl4I[0] = Kd4I[0] * (error4I[0] - errorPrevious4I[0]) / 0.001; // 미분항입니다.
		target_torque4I[0] = int(PControl4I[0] + IControl4I[0] + DControl4I[0]); // P, I, D 결과값을 더해줍니다.
		errorPrevious4I[0] = error4I[0];										 // 이전 에러값를 기억합니다.
		TargetTor[0] = target_torque4I[0];
		// if(AnalogInput1[0]> 150){

		// TargetTor[0] = 10;
		// target_Position[0] = 1;
		// target_velocity4I[0] = 1;
		initializing_constant[0] = ActualPos[0];
		fake_real_position[0] = ActualPos[0] - initializing_constant[0];

		// printf("initializing_constant: %d \t ActualPos: %d \t fake_real_position: %d", initializing_constant[0], ActualPos[0], fake_real_position[0]);
		// vel_init_flag = 1;
		// }
		// if (TargetTor[0] > 400)
		// {
		// 	TargetTor[0] = 400;
		// }
		// else if (TargetTor[0] < -400)
		// {
		// 	TargetTor[0] = -400;
		// }
	// }
		// cm_check = 0;

		// fprintf(isData_error, "\n\t error: %f", error4I[0]);
		// fprintf(isData_Torque, "\n\t TargetTor: %d",*pTargetTor);
		// fprintf(isData_pr_cnt, "\n\t pr_cnt: %d",IcrePos[0]);
		// fprintf(isData_vel, "\n\t ActualVel: %d",ActualVel[0]);

	// else
	// {
	// 	TargetTor[0] = 10;
	// 	init_flag = 1;
	}
}


// float enc_filtering(int present_enc)
// {
// 	double filter_output;

// 	filter_output = Filtering_enc.LowPassFilter(present_enc);
// 	return filter_output;
// }


void suction_operation(int op_mode)
{
	if (op_mode == 9)
	{
		all_stop();
	}

	else if (op_mode == 7 && cm_check == 1)
	{
		init_flag = 0;
		initialization();
		// initialization_vel();
	}

	else if (op_mode == 111 && cm_check == 1)
	{
		// RosNodeClass RosNodepub;

		ft_init_flag = 0;
		suction_trj_length(cm_length); // output: f_pos[0]

		if (f_pos[0] == prev_f_pos[0])
		{
			jtraj_active[0] = 0;
			cm_flag_1 = 555;
		}
		else
		{
			jtraj_active[0] = 1;
			cm_flag_1 = 333;
			// printf("******************* active **************");
		}

		if (jtraj_active[0] == 1) // acticve 신호 줘야함
		{
			jtraj_init_an[0] = IcrePos[0]; // current cnt
			jtraj_final_an[0] = f_pos[0];  // cmd cnt
			jtraj_counter[0] = 0;
			jtraj_active[0] = 0;
			// ROS_INFO("Command initialized");
			
			if (fabs(jtraj_final_an - jtraj_init_an) < 300)
			{
				J_traj_m1.const_alpha = 0.05;
				J_traj_m1.target_jacc = 40000;
			}
			else if (fabs(jtraj_final_an - jtraj_init_an) > 300 && fabs(jtraj_final_an - jtraj_init_an) < 700)
			{
				J_traj_m1.const_alpha = 0.3;
				J_traj_m1.target_jacc = 50000;
			}
			else
			{
				J_traj_m1.const_alpha = 0.8;
				J_traj_m1.target_jacc = 60000;
			}

			// J_traj_m1.target_jacc = 200000;							  // cnt/s^2 -> if target pos too low -> then need to decrease!!
			// J_traj_m1.movj_init(jtraj_init_an[0], jtraj_final_an[0]); // output: parameter init
			J_traj_m1.movj_init(jtraj_init_an[0], jtraj_final_an[0],J_traj_m1.target_jacc, J_traj_m1.const_alpha); // output: parameter init
																	  // ROS_INFO("%f, %f, %d",jtraj_init_an[i],jtraj_final_an[i],jtraj_counter[i]);
		}
		else
		{
			if (J_traj_m1.indy7_movj(jtraj_counter[0], jtraj_out_th[0]) == 1)
			{
				target_Position[0] = static_cast<int>(jtraj_out_th[0]); // type: double cmd output
				jtraj_counter[0]++;
			}
		}

		prev_f_pos[0] = f_pos[0];
		position_trj_pid(0, target_Position[0]);

		// if (abs(IcrePos[0] - f_pos[0]) < 10)
		// {
		// 	suction_cmd_done_msg.check = (int16_t)1;
		// 	suction_command_done_pub.publish(suction_cmd_done_msg);
		// }

	}
	else if (op_mode == 222 && cm_check == 1)
	{
		if(cm_length > 300)
		{
			cm_length = 300;
		}
		if(cm_length < -300)
		{
			cm_length = -300;
		}

		TargetTor[0] = cm_length;

	}
	// else if (op_mode == 333 && cm_check == 1)
	else if (op_mode == 333)	// only damping motion w/o target position
	{
		if (ft_init_flag == 0)
		{
			SW_forceM = 0.0002;
			SW_forceK = 0.0;
			SW_forceD = 0.008;

			// // Force_1D_control.adm_1D_init(0-Hadm_pos_cmd(i),0-Hadm_FT_data(i),dt);
			// Hadm_pos_cmd(i)=Force_1D_control.adm_1D_control((double)0,(double)0, Hadm_FT_data(i));

			Force_1D_control.adm_1D_MDK(SW_forceM, SW_forceD, SW_forceK);
			pr_cnt = (double)IcrePos[0];
			// Force_1D_control.adm_1D_init(-pr_cnt, (double)0, 0.001); // SW_forceK doesn't exist
			Force_1D_control.adm_1D_init(0, 0, 0.001); // SW_forceK exist
			ft_init_flag = 1;
			// printf("pr_cnt, %f", pr_cnt);
		}
		else
		{
			// ft_output_cnt = Force_1D_control.adm_1D_control((double)0,(double)0, Fz);// SW_forceK doesn't exist
			ft_output_cnt = Force_1D_control.adm_1D_control(pr_cnt,(double)0, Fz); // SW_forceK exist
			
			// printf("ft_output_cnt: %f \t Fz:%f \t ft_init_flag: %d \t pr_cnt: %d \t pFz: %f\n", ft_output_cnt, Fz, ft_init_flag, pr_cnt, pFz);
			// printf("ft_output_cnt: %f \t Fz:%f \t pFz: %f \t Fz_init: %f\n", ft_output_cnt, Fz, *pFz, Fz_init);
			fprintf(isData_ft_output_cnt, "\n\t isData_ft_output_cnt: %f", ft_output_cnt);
			// fprintf(isData_pr_cnt, "\n\t pr_cnt: %f",pr_cnt);

		}

		// double filtered_ft_output_cnt = enc_filtering(ft_output_cnt);
		// position_trj_pid_admit(0, filtered_ft_output_cnt);

		if (fake_real_position[0] > 0)
		{
			position_trj_pid_admit(0, ft_output_cnt);
		}


		// Force_1D_control.adm_1D_init(0-Hadm_pos_cmd(i),0-Hadm_FT_data(i),dt);
		// ft_output_cnt = Force_1D_control.adm_1D_control(pr_cnt,(double)0, Fz);
		// ft_output_cnt = Force_1D_control.adm_1D_control(0,(double)0, Fz);
		// printf("ft_output_cnt: %f \t Fz:%f \t ft_init_flag: %d \t pr_cnt: %d \t pFz: %f\n", ft_output_cnt, Fz, ft_init_flag, pr_cnt, pFz);
	}

	else if (op_mode == 555 && cm_check == 1)	// admitance control w target position
	{
		if (ft_init_flag == 0) // requiring initializing 
		{
			SW_forceM = 0.0005;
			SW_forceK = 0.01;
			SW_forceD = 2*sqrt(SW_forceM*SW_forceK); //0.00447213595
			// SW_forceD = 2*sqrt(SW_forceM*SW_forceK) + 0.01; // if oscillation existed
			// D = 2*sqrt(M*K) critical damping

			Force_1D_control.adm_1D_MDK(SW_forceM, SW_forceD, SW_forceK);
			pr_cnt = (double)IcrePos[0];

			suction_trj_length(cm_length-2);

			// Force_1D_control.adm_1D_init(f_pos[0]-pr_cnt, -1.5, 0.001); // SW_forceK exist

			/* bool Yoon_force_control::adm_1D_init(double Perror_init,double Ferror_init,double Sampling_time) :(Position error init, Force error init, sampling time)*/ 
			Force_1D_control.adm_1D_init(0, -1.5, 0.001); // SW_forceK exist
			ft_init_flag = 1;
			// printf("pr_cnt, %f", pr_cnt);
			// fprintf(isData_pr_cnt, "\n\t pr_cnt: %f",pr_cnt);
		}
		else
		{
			/* double Yoon_force_control::adm_1D_control(double xd, double Fd, double Fext) :(Desired position, desired force, force measured from FT sensor) */
			ft_output_cnt = Force_1D_control.adm_1D_control(pr_cnt,(double)-5, Fz); // SW_forceK exist
			// printf("ft_output_cnt: %f \t Fz:%f \t ft_init_flag: %d \t pr_cnt: %d \t pFz: %f\n", ft_output_cnt, Fz, ft_init_flag, pr_cnt, pFz);
			// printf("ft_output_cnt: %f \t Fz:%f \t pFz: %f \t Fz_init: %f\n", ft_output_cnt, Fz, *pFz, Fz_init);
			fprintf(isData_ft_output_cnt, "\n\t isData_ft_output_cnt: %f", ft_output_cnt);
		}

		// double filtered_ft_output_cnt = enc_filtering(ft_output_cnt);
		// position_trj_pid_admit(0, filtered_ft_output_cnt);

		position_trj_pid_admit(0, ft_output_cnt);

		// Force_1D_control.adm_1D_init(0-Hadm_pos_cmd(i),0-Hadm_FT_data(i),dt);
		// ft_output_cnt = Force_1D_control.adm_1D_control(pr_cnt,(double)0, Fz);
		// ft_output_cnt = Force_1D_control.adm_1D_control(0,(double)0, Fz);
		// printf("ft_output_cnt: %f \t Fz:%f \t ft_init_flag: %d \t pr_cnt: %d \t pFz: %f\n", ft_output_cnt, Fz, ft_init_flag, pr_cnt, pFz);
	}

	else if (op_mode == 444)
	{
		TargetTor[0] = 1;
	
	}
}

void position_trj_pid(int axis, int t_pos)
{	
	float Kp_trj[] = {25, }; // belt 19	 	50
	// float Ki_trj[] = {0.16,}; // belt 10		107
	float Ki_trj[] = {0.0,}; // belt 10		107
	float Kd_trj[] = {1,}; // belt 0.65	1.8
	float PControl_trj[] = {0,};
	float IControl_trj[] = {0,};
	float DContro_trj[] = {0,}; // 비례, 적분, 미분 제어항의 결과 값입니다.

	error[axis] = t_pos - fake_real_position[axis];
	PControl[axis] = Kp_trj[axis] * error[axis];		  // 비례항 입니다.
	IControl[axis] += Ki_trj[axis] * error[axis] * 0.001; // 적분항 입니다.
	DControl[axis] = Kd_trj[axis] * ActualVel[axis];	  // 미분항입니다.

	target_torque[axis] = (PControl[axis] + IControl[axis] - DControl[axis]); // P, I, D 결과값을 더해줍니다.
	// errorPrevious[axis] = error[axis];															//이전 에러값를 기억합니다.

	if (target_torque[axis] > 600)
	{
		target_torque[axis] = 600;
	}
	else if (target_torque[axis] < -600)
	{
		target_torque[axis] = -600;
	}
	TargetTor[axis] = target_torque[axis];

	// printf("TargetTor: %d", TargetTor[0]);

	fprintf(isData_Fz, "\n\t Fz: %f", Fz);
	fprintf(isData_xc, "\n\t xc: %f", Force_1D_control.xc);
	fprintf(isData_pr_cnt, "\n\t pr_cnt: %d",IcrePos[0]);
	fprintf(isData_error, "\n\t error: %f", error[0]);
	fprintf(isData_Torque, "\n\t TargetTor: %d",*pTargetTor);
	fprintf(isData_PControl, "\n\t PControl: %f",PControl[0]);
	fprintf(isData_IControl, "\n\t IControl: %f",IControl[0]);
	fprintf(isData_DControl, "\n\t DControl: %f",DControl[0]);

	// dead zone?
	if (fabs(error[0]) < 20)
	{
		// IControl[axis] -= Ki_trj[axis] * error[axis] * 0.001;
		// if (fabs(error[0]) < 10)
		// {
		// 	TargetTor[0] = 0;
		// }
		TargetTor[0] = 0;
	}
}

void position_trj_pid_admit(int axis, int t_pos)
{
	float Kp_trj[] = {43, }; // belt 19	 	50
	// float Ki_trj[] = {0.16,}; // belt 10		107
	float Ki_trj[] = {0.0,}; // belt 10		107
	float Kd_trj[] = {2.2,}; // belt 0.65	1.8
	float PControl_trj[] = {0,};
	float IControl_trj[] = {0,};
	float DContro_trj[] = {0,}; // 비례, 적분, 미분 제어항의 결과 값입니다.

	error[axis] = t_pos - fake_real_position[axis];
	PControl[axis] = Kp_trj[axis] * error[axis];		  // 비례항 입니다.
	IControl[axis] += Ki_trj[axis] * error[axis] * 0.001; // 적분항 입니다.
	DControl[axis] = Kd_trj[axis] * ActualVel[axis];	  // 미분항입니다.

	target_torque[axis] = (PControl[axis] + IControl[axis] - DControl[axis]); // P, I, D 결과값을 더해줍니다.
	// errorPrevious[axis] = error[axis];															//이전 에러값를 기억합니다.

	if (target_torque[axis] > 700)
	{
		target_torque[axis] = 700;
	}
	else if (target_torque[axis] < -700)
	{
		target_torque[axis] = -700;
	}
	TargetTor[axis] = target_torque[axis];

	// printf("TargetTor: %d", TargetTor[0]);

	fprintf(isData_Fz, "\n\t Fz: %f", Fz);
	fprintf(isData_xc, "\n\t xc: %f", Force_1D_control.xc);
	fprintf(isData_pr_cnt, "\n\t pr_cnt: %d",IcrePos[0]);
	fprintf(isData_error, "\n\t error: %f", error[0]);
	fprintf(isData_Torque, "\n\t TargetTor: %d",*pTargetTor);
	fprintf(isData_PControl, "\n\t PControl: %f",PControl[0]);
	fprintf(isData_IControl, "\n\t IControl: %f",IControl[0]);
	fprintf(isData_DControl, "\n\t DControl: %f",DControl[0]);


	// dead zone?
	if (fabs(error[0]) < 20)
	{
		// IControl[axis] -= Ki_trj[axis] * error[axis] * 0.001;
		// if (fabs(error[0]) < 10)
		// {
		// 	TargetTor[0] = 0;
		// }
		TargetTor[0] = 0;
	}
}


void ecatcheck(void *ptr)
{
	// rt_task_set_periodic(NULL, TM_NOW, (int)ms(1));

	int slave;

	while (1)
	{
		if (inOP && ((wkc < expectedWKC) || ec_group[currentgroup].docheckstate))
		{
			if (needlf)
			{
				needlf = FALSE;
				printf("\n");
			}
			/* one ore more slaves are not responding */
			ec_group[currentgroup].docheckstate = FALSE;
			ec_readstate();
			for (slave = 1; slave <= ec_slavecount; slave++)
			{
				if ((ec_slave[slave].group == currentgroup) && (ec_slave[slave].state != EC_STATE_OPERATIONAL))
				{
					ec_group[currentgroup].docheckstate = TRUE;
					if (ec_slave[slave].state == (EC_STATE_SAFE_OP + EC_STATE_ERROR))
					{
						printf("ERROR : slave %d is in SAFE_OP + ERROR, attempting ack.\n", slave);
						ec_slave[slave].state = (EC_STATE_SAFE_OP + EC_STATE_ACK);
						ec_writestate(slave);
					}
					else if (ec_slave[slave].state == EC_STATE_SAFE_OP)
					{
						printf("WARNING : slave %d is in SAFE_OP, change to OPERATIONAL.\n", slave);
						ec_slave[slave].state = EC_STATE_OPERATIONAL;
						ec_writestate(slave);
					}
					else if (ec_slave[slave].state > 0)
					{
						if (ec_reconfig_slave(slave, EC_TIMEOUTMON))
						{
							ec_slave[slave].islost = FALSE;
							printf("MESSAGE : slave %d reconfigured\n", slave);
						}
					}
					else if (!ec_slave[slave].islost)
					{
						/* re-check state */
						ec_statecheck(slave, EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
						if (!ec_slave[slave].state)
						{
							ec_slave[slave].islost = TRUE;
							printf("ERROR : slave %d lost\n", slave);
						}
					}
				}
				if (ec_slave[slave].islost)
				{
					if (!ec_slave[slave].state)
					{
						if (ec_recover_slave(slave, EC_TIMEOUTMON))
						{
							ec_slave[slave].islost = FALSE;
							printf("MESSAGE : slave %d recovered\n", slave);
						}
					}
					else
					{
						ec_slave[slave].islost = FALSE;
						printf("MESSAGE : slave %d found\n", slave);
					}
				}
			}
			if (!ec_group[currentgroup].docheckstate)
				printf(".");
		}
		usleep(250);
		// rt_task_wait_period(NULL); // wait for next cycle
	}
}

int main(int argc, char **argv)
{

	ros::init(argc, argv, "rec_suction_main");
	RosNodeClass RosNode;

    ros::NodeHandle nh;
	// Filtering_enc.LPF_par.CutOffFrequency = 200;

	// Force_1D_control.adm_1D_MDK(SW_forceM,SW_forceD,SW_forceK);
	// Force_1D_control.adm_1D_init(0-Hadm_pos_cmd(i),0-Hadm_FT_data(i),dt);
	// Force_1D_control.adm_1D_init(0.0, 0.0, 0.001);

	// // Force_1D_control.adm_1D_init(0-Hadm_pos_cmd(i),0-Hadm_FT_data(i),dt);
	// Hadm_pos_cmd(i)=Force_1D_control.adm_1D_control((double)0,(double)0, Hadm_FT_data(i));

	// ros::Publisher suction_command_return_pub = nh.advertise<rec_gripper_rgmc::suction_cmd>("suction_return_cmd", 100);

	// rec_gripper_rgmc::suction_cmd *suction_return_cmd_msg;		

    // ros::NodeHandle nh;
	// ros::Publisher suction_command_done_pub = nh.advertise<std_msgs::Int16>("suction_cmd_done", 100);
	// std_msgs::Int16 suction_cmd_done_msg;

	int iret1;
	printf("SOEM (Simple Open EtherCAT Master)\nSimple test\n");

	rt_task_create(&ecat_ch, "ecat_check_task", 0, 99, 0);
	rt_task_start(&ecat_ch, &ecatcheck, NULL);

	isData_Fz = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_Fz.txt", "wt");
	isData_xc = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_xc.txt", "wt");
	isData_error = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_error.txt", "wt");
	isData_Torque = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_Torque.txt", "wt");
	isData_pr_cnt = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_pr_cnt.txt", "wt");
	isData_PControl = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_PControl.txt", "wt");
	isData_IControl = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_IControl.txt", "wt");
	isData_DControl = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_DControl.txt", "wt");
	isData_ft_output_cnt = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_ft_output_cnt.txt", "wt");
	// isData_vel = fopen("/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/isData_vel.txt", "wt");

	isData1 = fopen("isdata1.txt","wt");
	// isData2 = fopen("isdata2.txt","wt");
	// isData3 = fopen("isdata3.txt","wt");
	// isData4 = fopen("isdata4.txt","wt");

	int ret;

	/* Perform auto-init of rt_print buffers if the task doesn't do so */
	rt_print_auto_init(1);

	signal(SIGTERM, signal_handler);
	signal(SIGINT, signal_handler);

	mlockall(MCL_CURRENT | MCL_FUTURE);

	inOP = ethercatMaster.init(TORQUE_MODE, "rteth0");

	if (inOP == FALSE)
	{
		printf("System Initialization Failed\n");
		return 0;
	}

	ret = rt_task_create(&my_task, "my_task", 0, 98, 0);
	rt_task_create(&print_task, "printing", 0, 80, 0);

	printf("Starting my_task...\n");
	ret = rt_task_start(&my_task, &my_task_proc, NULL);
	if (ret < 0)
	{
		fprintf(stderr, "Failed to start task: %s\n", strerror(-ret));
		return -1;
	}
	rt_task_start(&print_task, &print_run, NULL);

	// char key_MODE=0;
	// while (key_MODE=getchar())
	// {
	// 	if(key_MODE == 'a')
	// 	{sched_yield();}
	// 	else if(key_MODE == 'q')
	// 	{break;}
		
	// }
	while (run)
	{
		sched_yield();
	}

	printf("Deleting realtime task...\n");

	rt_task_delete(&my_task);
	rt_task_delete(&print_task);
	rt_task_delete(&ecat_ch);
	run = 0;
	printf("End of Program\n");

	return 0;
}
