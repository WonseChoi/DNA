#include <iostream>
#include <cctype>

#include <termios.h>
#include <unistd.h>

#include <ros/ros.h>

#include "ros/time.h"
#include "std_msgs/Int16.h"

#include "std_msgs/Int32.h"

#include "rec_gripper_rgmc/suction_cmd.h"
#include "Elmo_EtherCAT.h"

int rm_command[] = {0,0,0,0,};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "remote_rec_suction"); // Initializes Node Name

    ros::NodeHandle nh;

    // ros::Publisher motor_num_current_pub = nh.advertise<std_msgs::Int32>("motor_num_current", 100);  // = nh 라는 instance에서 <std_msgs> 데이터 구조로 motor_num_current 라는 토픽 명으로 발행하겠다.
    // ros::Publisher target_Position_pub = nh.advertise<std_msgs::Int16>("target_Position", 100);
    // ros::Publisher prismatic_length_pub = nh.advertise<std_msgs::Int16>("prismatic_length", 100);
    // ros::Publisher angle_of_rotation_pub = nh.advertise<std_msgs::Int16>("angle_of_rotation", 100);
    ros::Publisher initializing_pub = nh.advertise<std_msgs::Int16>("initializing", 100);
    ros::Publisher suction_command_pub = nh.advertise<rec_gripper_rgmc::suction_cmd>("suction_command", 100);

    ros::Rate loop_rate(10);

    std_msgs::Int32 motor_num_current_msg;
    std_msgs::Int16 target_Position_msg;
    std_msgs::Int16 initializing_msg;
    std_msgs::Int16 prismatic_length_msg;
    std_msgs::Int16 angle_of_rotation_msg;

    rec_gripper_rgmc::suction_cmd suction_cmd_msg;

    int32_t input_motor_num_current;
    int16_t input_target_Position;
    int16_t input_initializing_motor;
    int16_t input_prismatic_length;
    int16_t input_angle_of_rotation;
    int16_t mode_selection;

    while (ros::ok())
    {
        printf("---> \n");
		printf("[Gripper Control Panel] \n");
		printf("-1  - Quit\n");
		printf(" 7  - Initialization\n");
		printf(" 9  - All stop\n");
		printf("111 - Manual control\n");
		printf("222 - ### \n");
		printf("333 - [MD] force control \n");
		printf("555 - [MDK] force control \n");
		// printf("333 - Automatic control \n");
		// printf("555 - Demo for Tu_Berin \n");
		// printf("888 - for bin picking \n");
		// printf("999 - for shelf stowing \n");
		printf("<--- \n\n");

        std::cin >> mode_selection;
        if(!std::cin)
        {
            std::cout << "Wrong Input, try again." << std::endl;
            std::cin.clear();
            std::cin.ignore(INT_MAX, '\n');
            continue;
        }
        else if(mode_selection == -1)
        {
            printf("Quit Program...\n");
            break;
        }
        else if(mode_selection == 7)
        {
            printf("Initalizing mode\n");
            // initializing_msg.data = mode_selection;
            // initializing_pub.publish(initializing_msg);

            suction_cmd_msg.mode = mode_selection; // mode num
            suction_cmd_msg.length = rm_command[1]; // length
            suction_cmd_msg.angle = rm_command[2]; // angle
            suction_cmd_msg.check = 1; // check

            suction_command_pub.publish(suction_cmd_msg);
            continue;
        }
        else if(mode_selection == 9)
        {

            printf("All stop mode\n");
            rm_command[0]= mode_selection;
            //motor_num_current_pub.publish(motor_num_current_msg);
            //cmd_publish(rm_command);
            // rec_gripper_rgmc::suction_cmd suction_cmd_msg;
            suction_cmd_msg.mode = rm_command[0]; // mode num
            suction_cmd_msg.length = rm_command[1]; // length
            suction_cmd_msg.angle = rm_command[2]; // angle
            suction_cmd_msg.check = rm_command[3]; // check
            
            suction_command_pub.publish(suction_cmd_msg);
            
            continue;
        }
        
// input prismatic length
        else if(mode_selection == 111)
        {

            printf("Manual control selected\n");
            rm_command[0] = mode_selection;

            std::cout << "Input length (0 ~ 240) [mm]" << std::endl;
            std::cin >> input_target_Position;

            if(!std::cin)
            {
                std::cout << "Wrong Input, try again." << std::endl;
                std::cin.clear();
                std::cin.ignore(INT_MAX, '\n');
                continue;
            }
            else if(input_target_Position == -1)
            {
                // motor_num_current_msg.data = (int32_t)NUM_ELMO_DRIVER;
                // motor_num_current_pub.publish(motor_num_current_msg);
                // target_Position_msg.data = (int16_t)0;
                // target_Position_pub.publish(target_Position_msg);
                printf("Quit Program...\n");
                break;
            }
            else if(input_target_Position >= -60 && input_target_Position <= 240)
            { 
                rm_command[1] = input_target_Position;
                printf("input_target_Position: %d\n\n",input_target_Position);

                // rec_gripper_rgmc::suction_cmd suction_cmd_msg;
                suction_cmd_msg.mode = rm_command[0]; // mode num
                suction_cmd_msg.length = rm_command[1]; // length
                suction_cmd_msg.angle = 0; // angle
                suction_cmd_msg.check = 1;//rm_command[3]; // check
                
                suction_command_pub.publish(suction_cmd_msg);
                //cmd_publish(rm_command);
            }
        }
        else if(mode_selection == 222)
        {
            printf("current control selected\n");
            printf("****do not enter exceed range -300 - 300****\n");
            rm_command[0] = mode_selection;

            std::cout << "Input current (-300 ~ 300)" << std::endl;
            std::cin >> input_target_Position;

            if(!std::cin)
            {
                std::cout << "Wrong Input, try again." << std::endl;
                std::cin.clear();
                std::cin.ignore(INT_MAX, '\n');
                continue;
            }
            else if(input_target_Position == -1)
            {
                // motor_num_current_msg.data = (int32_t)NUM_ELMO_DRIVER;
                // motor_num_current_pub.publish(motor_num_current_msg);
                // target_Position_msg.data = (int16_t)0;
                // target_Position_pub.publish(target_Position_msg);
                printf("Quit Program...\n");
                break;
            }
            else if(input_target_Position >= -300 && input_target_Position <= 300)
            { 
                rm_command[1] = input_target_Position;
                printf("input_target_Position: %d\n\n",input_target_Position);

                // rec_gripper_rgmc::suction_cmd suction_cmd_msg;
                suction_cmd_msg.mode = rm_command[0]; // mode num
                suction_cmd_msg.length = rm_command[1]; // length
                suction_cmd_msg.angle = 0; // angle
                suction_cmd_msg.check = 1;//rm_command[3]; // check
                
                suction_command_pub.publish(suction_cmd_msg);
                //cmd_publish(rm_command);
            }

            suction_cmd_msg.mode = rm_command[0]; // mode num
            suction_cmd_msg.length = rm_command[1]; // length
            suction_cmd_msg.angle = 0; // angle
            suction_cmd_msg.check = 1;//rm_command[3]; // check

        }
        else if(mode_selection == 333)
        {
            printf("[MD] force control selected\n");
            rm_command[0] = mode_selection;

            // rec_gripper_rgmc::suction_cmd suction_cmd_msg;
            suction_cmd_msg.mode = rm_command[0]; // mode num
            suction_cmd_msg.length = 0; // length
            suction_cmd_msg.angle = 0; // angle
            suction_cmd_msg.check = 1;//rm_command[3]; // check
            
            suction_command_pub.publish(suction_cmd_msg);
        }
        else if(mode_selection == 555)
        {
            printf("[MDK] force control selected\n");
            rm_command[0] = mode_selection;

            // rec_gripper_rgmc::suction_cmd suction_cmd_msg;
            suction_cmd_msg.mode = rm_command[0]; // mode num
            suction_cmd_msg.length = 200; // length
            suction_cmd_msg.angle = 0; // angle
            suction_cmd_msg.check = 1;//rm_command[3]; // check
            
            suction_command_pub.publish(suction_cmd_msg);
        }
        
        else
        {
            printf("Wrong Input, try again.");
            continue;
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}
