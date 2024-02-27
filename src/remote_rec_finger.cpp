/* Grasping: [mightyZap 모터 사용] arduino 코드 기준으로 900(MIN) ~ 1850(MAX)
/* rotation: [Dynamixel ] ros from remote gripper 2200(MIN) ~ 850(MAX)
/* */

// #include "std_msgs/UInt16.h"
#include "ros/ros.h"	// ROS 기본 헤더파일 
//iostream string boost sstream vector map assert.h 파일들이 include 됨
#include "rec_gripper_rgmc/finger_rotation_cmd.h"		//finger_rotation_cmd.h 헤더파일
#include "rec_gripper_rgmc/finger_grasping_cmd.h"		//finger_grasping_cmd.h 헤더파일

// 2200 -> pinch
// 2465 -> 45 degree
// 850 -> supporting upder

int main(int argc, char **argv){
	ros::init(argc, argv, "remote_rec_finger"); //노드명 초기화
	ros::NodeHandle nh; //노드 핸들 선언
	ros::Publisher finger_grasping_command_pub = nh.advertise<rec_gripper_rgmc::finger_grasping_cmd>("finger_grasping_command",100); //arduino
	ros::Publisher finger_rotation_command_pub = nh.advertise<rec_gripper_rgmc::finger_rotation_cmd>("finger_rotation_command",100);
	// [finger_rotation_command라 토픽을 발행하는 퍼블리셔 finger_rotation_command_pub]
	// 퍼블리셔 선언, rec_gripper_rgmc 패키지의 finger_rotation_cmd 메시지 파일을 이용한
	// 퍼블리셔 finger_rotation_command_pub 작성한다. 토픽 명은 finger_rotation_command 이며,
	// 퍼블리셔 큐(queue) 사이즈를 100개로 설정한다는 것이다.

	ros::Rate loop_rate(2); //2Hz의 속도로 동작
	// 루프 주기를 설정한다. "2"라는 것은 2Hz의 속도를 말하는 것으로 0.02초 간격으로 처리가 반복된다.
	
	rec_gripper_rgmc::finger_grasping_cmd finger_grasping_cmd_msg; //Practice형식 메시지 변수 선언
	rec_gripper_rgmc::finger_rotation_cmd finger_rotation_cmd_msg; //Practice형식 메시지 변수 선언
	// rec_gripper_rgmc 프로젝트 이름, finger_rotation_cmd 메시지 파일 이름
	// finger_rotation_cmd 파일 형식으로 finger_rotation_cmd_msg 메시지를 선언

	int init_loc_grap = 1050;
	int init_loc_release = 100;
	int init_max_cur = 400;
	int loc_grap = init_loc_grap;
	int loc_release = init_loc_release;
	int max_cur = init_max_cur;
	int mode = 0;
	int temp = 0;
	int input_mode = 0;
	int loop = 1;

	int initial_position = 2150;
	int middle_position = 1450;
	int max_position = 900;

	while(ros::ok()){
		if (loop == 0){
			break;
		}
		finger_rotation_cmd_msg.stamp=ros::Time::now();

		printf("---> \n");
		printf("[Arm Control Panel] \n");
		printf("0 - Quit\n");
		printf("11 - initial grasping position\n");
		printf("22 - 50 Percent grasping\n");
		printf("33 - 100 Percent grasping\n");
		printf("************************************\n");
		printf("44 - Pinching & parallel graping mode\n");
		printf("55 - 45 Degree grasping mode\n");
		printf("66 - Supporting under the object mode\n");
		printf("<--- \n\n");

		scanf("%d", &input_mode);

		switch (input_mode){
			case 0:
				finger_rotation_cmd_msg.operating_mode =0;
				loop = 0;
				break;
			case 11:
				finger_rotation_cmd_msg.operating_mode =1;
				finger_rotation_cmd_msg.finger_rotation_cmd =initial_position;
				finger_grasping_cmd_msg.grasping_width = 900;
				finger_grasping_cmd_msg.suction_operating = 0;
				break;
			case 22:
				finger_rotation_cmd_msg.operating_mode =1;
				finger_rotation_cmd_msg.finger_rotation_cmd =initial_position;
				finger_grasping_cmd_msg.grasping_width = 1500;
				finger_grasping_cmd_msg.suction_operating = 0;
				break;
			case 33:
				finger_rotation_cmd_msg.operating_mode =1;
				finger_rotation_cmd_msg.finger_rotation_cmd =initial_position;
				finger_grasping_cmd_msg.grasping_width = 2100;
				finger_grasping_cmd_msg.suction_operating = 0;
				break;

			case 44:									//Pinching & parallel graping mode
				finger_rotation_cmd_msg.operating_mode =1;
				finger_rotation_cmd_msg.finger_rotation_cmd =initial_position;
				finger_grasping_cmd_msg.grasping_width = 900;
				finger_grasping_cmd_msg.suction_operating = 0;
				break;
			case 55:									//45 Degree grasping mode
				finger_rotation_cmd_msg.operating_mode =1;
				finger_rotation_cmd_msg.finger_rotation_cmd =middle_position;
				finger_grasping_cmd_msg.grasping_width = 900;
				finger_grasping_cmd_msg.suction_operating = 0;
				break;
			case 66:									//Supporting under the object mode
				finger_rotation_cmd_msg.operating_mode =1;
				finger_rotation_cmd_msg.finger_rotation_cmd =max_position;
				finger_grasping_cmd_msg.grasping_width = 900;
				finger_grasping_cmd_msg.suction_operating = 0;
				break;

		}
		ROS_INFO("MODE: %d\tORDER: %d\tG_ORDER: %d",finger_rotation_cmd_msg.operating_mode, finger_rotation_cmd_msg.finger_rotation_cmd, finger_grasping_cmd_msg.grasping_width);
		finger_rotation_command_pub.publish(finger_rotation_cmd_msg);
		finger_grasping_command_pub.publish(finger_grasping_cmd_msg);
		sleep(1);
		// finger_rotation_cmd_msg.operating_mode =0;
		// finger_rotation_command_pub.publish(finger_rotation_cmd_msg);
		// finger_grasping_command_pub.publish(finger_grasping_cmd_msg);
	}
	return 0;
}
