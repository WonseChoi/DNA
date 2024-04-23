#include <iostream>
#include <cctype>

#include <termios.h>
#include <unistd.h>
#include <math.h>

#include <ros/ros.h>

#include "ros/time.h"
#include "std_msgs/Int16.h"
#include "std_msgs/Int32.h"

#include "rec_gripper_rgmc/finger_rotation_cmd.h"
#include "rec_gripper_rgmc/finger_grasping_cmd.h"
#include "rec_gripper_rgmc/suction_cmd.h" //previous four
#include "rec_gripper_rgmc/gripper_command.h"
#include "Elmo_EtherCAT.h"

void calculating_grasping_width(int o_width, int g_force);
void calculating_suction_finish_stroke(int o_width);
void remote_grasping_command();
void remote_rotation_command(float grasping_mode);
void remote_suction_command();
void finger_rotation_cmd_retrun_Callback();

int suction_stroke_cmd;
int suction_operation_cmd;
int finger_rotation_cmd;
int grasping_width_cmd;
int suction_check_cmd;
int suction_operation_check_cmd;
int rotation_check_cmd;
int grasping_check_cmd;

int rm_grasping_command[] = {0,0,0,0,};
int rm_rotation_command[] = {0,0,0,0,};
int rm_suction_command[] = {0,0,0,0,};

int initial_position = 2150;
int middle_position = 1450;
int max_position = 900;


void cmd_bridge_Callback(const rec_gripper_rgmc::gripper_command::ConstPtr &msg)
{

    // int32 suction_stroke
    // int32 finger_rotation
    // int32 grasping_width
    // int32 suction_check
    // int32 rotation_check
    // int32 grasping_check

    suction_stroke_cmd = msg->suction_stroke;
    suction_operation_cmd = msg->suction_operation;
    finger_rotation_cmd = msg->finger_rotation;
    grasping_width_cmd = msg->grasping_width;           // object width
    suction_check_cmd = msg->suction_check;
    suction_operation_check_cmd = msg->suction_operation_check;
    rotation_check_cmd = msg->rotation_check;
    grasping_check_cmd = msg->grasping_check;

    // printf("suction_stroke_cmd: %d\n", suction_stroke_cmd);
    // printf("suction_operation_cmd: %d\n", suction_operation_cmd);
    // printf("finger_rotation_cmd: %d\n", finger_rotation_cmd);
    // printf("grasping_width_cmd (obecjt): %d\n", grasping_width_cmd);        //object width
    // printf("suction_check_cmd: %d\n", suction_check_cmd);
    // printf("suction_operation_check_cmd: %d\n", suction_operation_check_cmd);
    // printf("rotation_check_cmd: %d\n", rotation_check_cmd);
    // printf("grasping_check_cmd: %d\n", grasping_check_cmd);
}
void finger_rotation_retrun_Callback(const rec_gripper_rgmc::finger_rotation_cmd::ConstPtr &msg)
{
    rotation_check_cmd = msg->finger_rotation_check;
    printf("%d", rotation_check_cmd);
}

void calculating_grasping_width(int o_width, int g_force)
{
    // init: 900 / full grasping: 1915

    float temp_width;
    float calculated_width;
    float result_width;

    temp_width = 2.4 * sqrt(140 - 0.84 * o_width) - 6.3;
    calculated_width = 800 + 1115 / 22 * temp_width;
    rm_grasping_command[0] = calculated_width + (1915 - calculated_width) * g_force / 100;

    // return result_width
}

void calculating_suction_finish_stroke(int o_width)
{
    // rm_suction_command[1] = 123;
    // float
}

void remote_grasping_command()
{
    // rm_grasping_command[0] = 0;         // grasping_width               *
    rm_grasping_command[1] = suction_operation_cmd;         // suction_operating            *
    rm_grasping_command[2] = 0;         // grasping_check
    rm_grasping_command[3] = 0;         // suction_operating_check
}

void remote_rotation_command(float grasping_mode)
{
    // if (grasping_mode == 90)
    // {
    //     rm_rotation_command[2] = max_position;
    // }
    // else if (grasping_mode == 0)
    // {
    //     rm_rotation_command[2] = initial_position; // bin picking mode 
    // }
    if (grasping_mode <= 90 && grasping_mode >= 0)
    {
        rm_rotation_command[2] = int(initial_position - (grasping_mode / 90.0) * (initial_position - max_position));
        printf("%f", grasping_mode);
        printf("%d", rm_rotation_command[2]);
    }
    else
    {
    }

    if (rm_rotation_command[2] > 2150)
    {
        rm_rotation_command[2] = 2150;
    }
    else if (rm_rotation_command[2] < 900)
    {
        rm_rotation_command[2] = 900;
    }

    rm_rotation_command[0] = 0;         // stamp
    rm_rotation_command[1] = 1;         // operating_mode
    // rm_rotation_command[2] = finger_rotation_cmd;         // finger_rotation_cmd          *
    rm_rotation_command[3] = 0;         // finger_rotation_check
}

void remote_suction_command()
{
    rm_suction_command[0] = 111;          // mode
    if (suction_stroke_cmd < 0)
    {
        suction_stroke_cmd = 1;
    }
    if(suction_stroke_cmd > 215)
    {
        suction_stroke_cmd = 215;
    }
    rm_suction_command[1] = suction_stroke_cmd;          // length       *
    rm_suction_command[2] = 0;          // angle
    rm_suction_command[3] = 0;          // check
}

int main(int argc, char **argv)
{

    // int initial_position = 2150;
    // int middle_position = 1450;
    // int max_position = 900;

    ros::init(argc, argv, "command_bridge"); // Initializes Node Name

    ros::NodeHandle nh;

    // ros::Publisher motor_num_current_pub = nh.advertise<std_msgs::Int32>("motor_num_current", 100);  // = nh 라는 instance에서 <std_msgs> 데이터 구조로 motor_num_current 라는 토픽 명으로 발행하겠다.
    // ros::Publisher target_Position_pub = nh.advertise<std_msgs::Int16>("target_Position", 100);
    // ros::Publisher prismatic_length_pub = nh.advertise<std_msgs::Int16>("prismatic_length", 100);
    // ros::Publisher angle_of_rotation_pub = nh.advertise<std_msgs::Int16>("angle_of_rotation", 100);
    ros::Publisher finger_grasping_command_pub = nh.advertise<rec_gripper_rgmc::finger_grasping_cmd>("finger_grasping_command", 100); // arduino
    ros::Publisher finger_rotation_command_pub = nh.advertise<rec_gripper_rgmc::finger_rotation_cmd>("finger_rotation_command", 100);
    ros::Publisher suction_command_pub = nh.advertise<rec_gripper_rgmc::suction_cmd>("suction_command", 100);
    ros::Publisher command_bridge_return_pub = nh.advertise<rec_gripper_rgmc::gripper_command>("return_command", 100);
    // ros::Publisher initializing_pub = nh.advertise<std_msgs::Int16>("initializing", 100);

    ros::Subscriber command_bridge_sub = nh.subscribe("total_command", 100, cmd_bridge_Callback);
    ros::Subscriber finger_rotation_return_sub = nh.subscribe("finger_rotation_return", 100, finger_rotation_retrun_Callback);

    ros::Rate loop_rate(10);

    rec_gripper_rgmc::finger_grasping_cmd finger_grasping_cmd_msg;
    rec_gripper_rgmc::finger_rotation_cmd finger_rotation_cmd_msg;
    rec_gripper_rgmc::suction_cmd suction_cmd_msg;
    rec_gripper_rgmc::gripper_command gripper_command_return_msg;

    // std_msgs::Int32 motor_num_current_msg;
    // std_msgs::Int16 target_Position_msg;
    // std_msgs::Int16 initializing_msg;
    // std_msgs::Int16 prismatic_length_msg;
    // std_msgs::Int16 angle_of_rotation_msg;

    int32_t input_motor_num_current;
    int16_t input_target_Position;
    int16_t input_initializing_motor;
    int16_t input_prismatic_length;
    int16_t input_angle_of_rotation;
    int16_t mode_selection;

    while (ros::ok())
    {
        // printf("---> \n");
        // printf("[Gripper Control Panel] \n");
        // printf("-1  - Quit\n");
        // printf(" 7  - Initialization\n");
        // printf(" 9  - All stop\n");
        // printf("111 - Manual control\n");
        // printf("222 - ### \n");
        // // printf("333 - Automatic control \n");
        // // printf("555 - Demo for Tu_Berin \n");
        // // printf("888 - for bin picking \n");
        // // printf("999 - for shelf stowing \n");
        // printf("<--- \n\n");

        if (suction_check_cmd == 1 && suction_operation_check_cmd == 1 && rotation_check_cmd == 1 && grasping_check_cmd == 1)
        {
            finger_rotation_cmd_msg.operating_mode = 1;
            int grasping_force = 0; // 0 ~ 100

            calculating_grasping_width(grasping_width_cmd, grasping_force);


            // if (suction_check_cmd == 2)
            // {
            //     calculating_suction_finish_stroke(O_size);

            // }

            // remote_grasping_command();
            remote_rotation_command(finger_rotation_cmd);
            // remote_suction_command();

            // printf("\n\e[32;1m \t [rm_grasping_command] \t [0]: %d \t [1]: %d \t [2]: %d \t [3]: %d  \e[0m", rm_grasping_command[0], rm_grasping_command[1], rm_grasping_command[2], rm_grasping_command[3]);  
            // printf("\n\e[32;1m \t [rm_rotation_command] \t [0]: %d \t [1]: %d \t [2]: %d \t [3]: %d  \e[0m", rm_rotation_command[0], rm_rotation_command[1], rm_rotation_command[2], rm_rotation_command[3]);  
            // printf("\n\e[32;1m \t [rm_suction_command] \t [0]: %d \t [1]: %d \t [2]: %d \t [3]: %d  \e[0m", rm_suction_command[0], rm_suction_command[1], rm_suction_command[2], rm_suction_command[3]);  
            printf("\n");	



        // suction_cmd_msg.length = calculating_suction_finish_stroke(grasping_width_cmd) // suciton finishing position

        // finger_grasping_cmd_msg.grasping_width = rm_grasping_command[0];            // grasping width
        // finger_grasping_cmd_msg.suction_operating = rm_grasping_command[1];         // suction operating
        // finger_grasping_cmd_msg.grasping_check = rm_grasping_command[2];            // grasping checking
        // finger_grasping_cmd_msg.suction_operating_check = rm_grasping_command[3];   // suction operating checking

        // finger_rotation_command_pub.stamp = rm_rotation_command[0];                 // stamp
        // finger_rotation_command_pub.operating_mode = rm_rotation_command[1];        // dynamixel operating mode [1: position mode]
        // finger_rotation_command_pub.finger_rotation_cmd = rm_rotation_command[2];   // finger rotating command
        // finger_rotation_command_pub.finger_rotation_check = rm_rotation_command[3]; // finger rotating checking

        // suction_cmd_msg.mode = rm_suction_command[0];   // mode num
        // suction_cmd_msg.length = rm_suction_command[1]; // length
        // suction_cmd_msg.angle = rm_suction_command[2];  // angle
        // suction_cmd_msg.check = rm_suction_command[3];  // check


        // std::cin >> mode_selection;
        // if (!std::cin)
        // {
        //     std::cout << "Wrong Input, try again." << std::endl;
        //     std::cin.clear();
        //     std::cin.ignore(INT_MAX, '\n');
        //     continue;
        // }
        // else if (mode_selection == -1)
        // {
        //     printf("Quit Program...\n");
        //     break;
        // }
        // else if (mode_selection == 7)
        // {
        //     printf("Initalizing mode\n");
        //     // initializing_msg.data = mode_selection;
        //     // initializing_pub.publish(initializing_msg);
        //     continue;
        // }
        // else if (mode_selection == 9)
        // {

        //     printf("All stop mode\n");
        //     // rm_mode[0]= mode_selection;
        //     // motor_num_current_pub.publish(motor_num_current_msg);
        //     // cmd_publish(rm_mode);
        //     // rec_gripper_rgmc::suction_cmd suction_cmd_msg;
        //     // suction_cmd_msg.mode = rm_mode[0]; // mode num
        //     // suction_cmd_msg.length = rm_mode[1]; // length
        //     // suction_cmd_msg.angle = rm_mode[2]; // angle
        //     // suction_cmd_msg.check = rm_mode[3]; // check

        //     suction_command_pub.publish(suction_cmd_msg);

        //     continue;
        // }

        // // input prismatic length
        // else if (mode_selection == 111)
        // {

        //     printf("Manual control selected\n");

        //     std::cout << "Input length (0 ~ 240) [mm]" << std::endl;
        //     std::cin >> input_target_Position;

        //     if (!std::cin)
        //     {
        //         std::cout << "Wrong Input, try again." << std::endl;
        //         std::cin.clear();
        //         std::cin.ignore(INT_MAX, '\n');
        //         continue;
        //     }
        //     else if (input_target_Position == -1)
        //     {
        //         // motor_num_current_msg.data = (int32_t)NUM_ELMO_DRIVER;
        //         // motor_num_current_pub.publish(motor_num_current_msg);
        //         // target_Position_msg.data = (int16_t)0;
        //         // target_Position_pub.publish(target_Position_msg);
        //         printf("Quit Program...\n");
        //         break;
        //     }
        //     else if (input_target_Position >= -60 && input_target_Position <= 240)
        //     {
        //         // rm_mode[1] = input_target_Position;
        //         printf("input_target_Position: %d\n\n", input_target_Position);

        //         // rec_gripper_rgmc::suction_cmd suction_cmd_msg;
        //         // suction_cmd_msg.mode = rm_mode[0]; // mode num
        //         // suction_cmd_msg.length = rm_mode[1]; // length
        //         // suction_cmd_msg.angle = 0; // angle
        //         // suction_cmd_msg.check = 1;//rm_mode[3]; // check

        //         suction_command_pub.publish(suction_cmd_msg);
        //         // cmd_publish(rm_mode);
        //     }
        // }

        // else
        // {
        //     printf("Wrong Input, try again.");
        //     continue;
        // }


            finger_grasping_cmd_msg.grasping_width = rm_grasping_command[0];
            finger_grasping_cmd_msg.suction_operating = suction_operation_cmd;
            finger_grasping_cmd_msg.grasping_check = 0;
            finger_grasping_cmd_msg.suction_operating_check = 0;
            
            finger_rotation_cmd_msg.stamp=ros::Time::now();
            finger_rotation_cmd_msg.operating_mode = rm_rotation_command[1];
            finger_rotation_cmd_msg.finger_rotation_cmd = rm_rotation_command[2];
            finger_rotation_cmd_msg.finger_rotation_check = 0;

            suction_cmd_msg.mode = 111; // mode num
            suction_cmd_msg.length = suction_stroke_cmd; // length
            suction_cmd_msg.angle = rm_suction_command[2]; // angle
            suction_cmd_msg.check = 1; // check


            finger_grasping_command_pub.publish(finger_grasping_cmd_msg);       // finger grasping && suction operating
            finger_rotation_command_pub.publish(finger_rotation_cmd_msg);       // finger rotating command
            suction_command_pub.publish(suction_cmd_msg);                       // suction stroke command

            suction_check_cmd = 0;
            suction_operation_check_cmd = 0;
            rotation_check_cmd = 0;
            grasping_check_cmd = 0;

            // gripper_command_return_msg.suction_check = 1;
            // gripper_command_return_msg.suction_operation_check = 1;
            // gripper_command_return_msg.grasping_check = 1;
        }
        if (suction_check_cmd == 3)
        {
            suction_cmd_msg.mode = 333; // mode num
            suction_cmd_msg.check = 1; // check

            suction_command_pub.publish(suction_cmd_msg);                       // suction stroke command
            
            suction_check_cmd = 0;
            suction_operation_check_cmd = 0;
            rotation_check_cmd = 0;
            grasping_check_cmd = 0;
        }

        if (suction_check_cmd == 4)
        {
            suction_cmd_msg.mode = 444; // mode num
            suction_cmd_msg.check = 1; // check

            suction_command_pub.publish(suction_cmd_msg);                       // suction stroke command
            
            suction_check_cmd = 0;
            suction_operation_check_cmd = 0;
            rotation_check_cmd = 0;
            grasping_check_cmd = 0;
        }

        if (suction_check_cmd == 5)
        {
            suction_cmd_msg.mode = 555; // mode num
            suction_cmd_msg.check = 1; // check
            suction_cmd_msg.length = 200; // length

            suction_command_pub.publish(suction_cmd_msg);                       // suction stroke command
            
            suction_check_cmd = 0;
            suction_operation_check_cmd = 0;
            rotation_check_cmd = 0;
            grasping_check_cmd = 0;
        }

        gripper_command_return_msg.rotation_check == rotation_check_cmd;

        if (gripper_command_return_msg.rotation_check == 2)
        {
            command_bridge_return_pub.publish(gripper_command_return_msg);      // return the status
            gripper_command_return_msg.rotation_check = 1;
        }
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}