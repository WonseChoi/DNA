#include "ros/ros.h"
#include "rec_gripper_rgmc/finger_rotation_cmd.h"
#include "../include/dynamixel_workbench_toolbox/dynamixel_workbench.h"

// subscriber

const char* port_name = "/dev/ttyUSB0";
// const char* port_name = "/dev/ttyUSB1";
int baud_rate = 57600;
int dxl_id;
int loop = 1;
int operating_mode;
int finger_rotation_cmd;
int max_cur = 400;
int temp = 0;
int get_data;
int get_data2;
float time_stamp = 0;

int32_t get_present_position;

int command_flag;

// 2250 -> pinch
// 1550 -> 45 degree
// 900 -> supporting upder

void finger_rotation_cmd_Callback(const rec_gripper_rgmc::finger_rotation_cmd::ConstPtr& msg){
	operating_mode = msg->operating_mode;
	
	if (msg->finger_rotation_cmd >= 2250)
	{
		finger_rotation_cmd = 2250;
	}
	else if (msg->finger_rotation_cmd <= 900)
	{
		finger_rotation_cmd = 900;
	}
	else
	{
		finger_rotation_cmd = msg->finger_rotation_cmd;
	}
	command_flag = 0;
}

int main(int argc, char **argv){

	// if (argc < 4) {
	// 	printf("Please set '-port_name', '-baud_rate', '-dynamixel id' arguments for connected Dynamixels [/dev/ttyUSB0 57600 1 or 2 (Dxl_ID)] \n");
	// 	// printf("It might be [/dev/ttyUSB0 57600 1 or 2 (Dxl_ID)]")
	// 	return 0;
	// }
	// else
	// {
	// 	port_name = argv[1];
	// 	baud_rate = atoi(argv[2]);
	// 	dxl_id = atoi(argv[3]);
	// }

	port_name = "/dev/ttyUSB0";
	// port_name = "/dev/ttyUSB1";
	baud_rate = 57600;
	dxl_id = 2;
	
	DynamixelWorkbench dxl_wb;

	const char *log;
	bool result = false;

	uint16_t model_number = 0;

	result = dxl_wb.init(port_name, baud_rate, &log);
	if (result == false)
	{
		printf("%s\n", log);
		printf("Failed to init\n");

		return 0;
	}
	else
	{
		printf("Succeed to init(%d)\n", baud_rate);  
		result = dxl_wb.ping(dxl_id, &model_number, &log);
	}
	if (result == false)
	{
		printf("%s\n", log);
		printf("Failed to ping\n");
	}
	else
	{
	printf("Succeed to ping\n");
	printf("id : %d, model_number : %d\n", dxl_id, model_number);
	}

	result = dxl_wb.currentBasedPositionMode(dxl_id, max_cur, &log);
	if (result == false) {
		printf("%s\n ", log);
		printf("Failed to change current based position mode\n");
	}
	else
	{
		printf("Succeed to change current based position mode\n");
	}

	ros::init(argc, argv, "rec_finger_rotation"); //노드명 초기화
	ros::NodeHandle nh; //노드 핸들 선언

	ros::Subscriber finger_rotation_command_sub = nh.subscribe("finger_rotation_command", 100, finger_rotation_cmd_Callback);
	// 서브스크라이버 선언, rec_gripper_rgmc 패키지의 
	// 서브스크라이버 topic_sub_cust를 작성한다. 토픽 명은 finger_rotation_command 이며,
	// 서브스크라이버 큐(queue) 사이즈를 100개로 설정한다는 뜻
	
	ros::Publisher finger_rotation_command_return_pub = nh.advertise<rec_gripper_rgmc::finger_rotation_cmd>("finger_rotation_return",100);
	rec_gripper_rgmc::finger_rotation_cmd finger_rotation_cmd_return_msg;
	// 퍼블리셔 선언, rec_gripper_rgmc 패키지의 finger_rotation_cmd 메시지 파일을 이용한
	// 퍼블리셔 finger_rotation_command_pub 를 작성한다. 토픽 명은 finger_rotation_command 이며,
	// 퍼블리셔 큐(queue) 사이즈를 100개로 설정한다는 것이다.
	
	while (ros::ok()){		
		if (operating_mode == 1){
			dxl_wb.goalPosition(dxl_id, finger_rotation_cmd);
			operating_mode = 0;
		}
		// if (operating_mode == 2){
		// 	max_cur = finger_rotation_cmd;
		// 	result = dxl_wb.currentBasedPositionMode(dxl_id, max_cur, &log);
		// 	if (result == false) {
		// 		printf("%s\n", log);
		// 		printf("Failed to change current based position mode\n");
		// 	}
		// 	else
		// 	{
		// 		printf("Succeed to change current based position mode\n");
		// 	}
		// 	operating_mode = 0;
		// }
		result = dxl_wb.itemRead(dxl_id, "Present_Current", &get_data, &log);
		result = dxl_wb.itemRead(dxl_id, "Present_Position", &get_data2, &log); // itemRead: Bool

		if (abs(get_data2 - finger_rotation_cmd) < 20)
		{
			if (command_flag < 1)
			{
				finger_rotation_cmd_return_msg.finger_rotation_check = 2;
				finger_rotation_command_return_pub.publish(finger_rotation_cmd_return_msg);
				// printf("\n returning command");
				command_flag = 2;
			}
			else
			{
				// printf("\n returning command");
				// printf("%d", command_flag);
			}
		}

		if (get_data > 32768)
		  {
		    get_data = get_data - 65536;
		  }
		  if (result == false)
		  {
		    printf("%s\n", log);
		    printf("Failed to get present Present_Current\n");
		  }

		time_stamp = time_stamp + 1;
		// printf("\e[37;1m [%.1f]\t",time_stamp);
		// printf("Present_Current : %d\t", (int32_t)get_data);
		// printf("Present_Position : %d\n", (int32_t)get_data2);
		// r_msg1.current = (int32_t)get_data;
		// r_msg1.position = (int32_t)get_data2;
		// topic_return.publish(r_msg1);	

		sleep(1);

		ros::spinOnce();
	}

	return 0;

	

}
