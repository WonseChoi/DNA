#include <iostream>
#include <cctype>

#include <termios.h>
#include <unistd.h>

#include <ros/ros.h>

#include "ros/time.h"
#include "std_msgs/Int16.h"
#include "std_msgs/Int32.h"
#include "std_msgs/UInt16.h"

#include "rec_gripper_rgmc/gripper_command.h"
#include "Elmo_EtherCAT.h"


void cmd_bridge_return_Callback(const rec_gripper_rgmc::gripper_command::ConstPtr &msg)
{

    // int32 suction_stroke
    // int32 suction_operation
    // int32 finger_rotation
    // int32 grasping_width
    // int32 suction_check
    // int32 suction_operation_check
    // int32 rotation_check
    // int32 grasping_check

    printf("suction_stroke_cmd: %d\n", msg->suction_stroke);
    printf("suction_operation_cmd: %d\n", msg->suction_operation);
    printf("finger_rotation_cmd: %d\n", msg->finger_rotation);
    printf("grasping_width_cmd (obecjt): %d\n", msg->grasping_width);        //object width
    printf("suction_check_cmd: %d\n", msg->suction_check);
    printf("suction_operation_check_cmd: %d\n", msg->suction_operation_check);
    printf("rotation_check_cmd: %d\n", msg->rotation_check);
    printf("grasping_check_cmd: %d\n", msg->grasping_check);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "temp_pub"); // Initializes Node Name
    ros::NodeHandle nh;
    ros::Publisher temp_pub_pub = nh.advertise<rec_gripper_rgmc::gripper_command>("total_command", 100); // temp publisher
    ros::Rate loop_rate(10);

    ros::Subscriber command_bridge_return_sub = nh.subscribe("return_command", 100, cmd_bridge_return_Callback);


    rec_gripper_rgmc::gripper_command temp_msg;

    int mode_selection;

    int16_t input_suction_stroke;
    int16_t input_suction_operation;
    int16_t input_finger_rotation;
    int16_t input_grasping_width;
    int16_t suction_check;
    int16_t suction_operation_check;
    int16_t rotation_check;
    int16_t grasping_check;

    {
        while (ros::ok())
        {
            printf("---> \n");
            printf("[Gripper Control Panel] \n");
            printf("-1  - Quit\n");
            printf(" 9  - All stop\n");
            printf("111 - Manual control\n");
            printf("<--- \n\n");

            std::cin >> mode_selection;
            if (!std::cin)
            {
                std::cout << "Wrong Input, try again." << std::endl;
                std::cin.clear();
                std::cin.ignore(INT_MAX, '\n');
                continue;
            }
            else if (mode_selection == -1)
            {
                printf("Quit Program...\n");
                break;
            }

            else if (mode_selection == 111)
            {

                printf("Manual control selected\n");

                std::cout << "Input suction stroke (0 ~ 240) [mm]" << std::endl;
                std::cin >> input_suction_stroke;
                if (!std::cin)
                {
                    std::cout << "Wrong Input, try again." << std::endl;
                    std::cin.clear();
                    std::cin.ignore(INT_MAX, '\n');
                    continue;
                }
                else if (input_suction_stroke == -1)
                {
                    printf("Quit Program...\n");
                    break;
                }

                else if (input_suction_stroke >= 0 && input_suction_stroke <= 240)
                {
                    temp_msg.suction_stroke = input_suction_stroke;
                    temp_msg.suction_check = 1;
                    printf("input_suction_stroke: %d\n\n", input_suction_stroke);


                    std::cout << "Input suction operation [0 / 1]" << std::endl;
                    std::cin >> input_suction_operation;
                    if (!std::cin)
                    {
                        std::cout << "Wrong Input, try again." << std::endl;
                        std::cin.clear();
                        std::cin.ignore(INT_MAX, '\n');
                        continue;
                    }
                    else if (input_suction_operation == -1)
                    {
                        printf("Quit Program...\n");
                        break;
                    }
                    else if (input_suction_operation >= 0 && input_suction_operation <= 1)
                    {
                        temp_msg.suction_operation = input_suction_operation;
                        temp_msg.suction_operation_check = 1;
                        printf("input_suction_operation: %d\n\n", input_suction_operation);


                        std::cout << "Input finger rotation (0 ~ 90) [deg]" << std::endl;
                        std::cin >> input_finger_rotation;
                        if (!std::cin)
                        {
                            std::cout << "Wrong Input, try again." << std::endl;
                            std::cin.clear();
                            std::cin.ignore(INT_MAX, '\n');
                            continue;
                        }
                        else if (input_finger_rotation == -1)
                        {
                            printf("Quit Program...\n");
                            break;
                        }
                        else if (input_finger_rotation >= 0 && input_finger_rotation <= 90)
                        {
                            temp_msg.finger_rotation = input_finger_rotation;
                            temp_msg.rotation_check = 1;
                            printf("input_finger_rotation: %d\n\n", input_finger_rotation);

                            std::cout << "Input Object width (0 ~ 150) [mm]" << std::endl;
                            std::cout << "********** open [150] ***********" << std::endl;
                            std::cin >> input_grasping_width;
                            if (!std::cin)
                            {
                                std::cout << "Wrong Input, try again." << std::endl;
                                std::cin.clear();
                                std::cin.ignore(INT_MAX, '\n');
                                continue;
                            }
                            else if (input_grasping_width == -1)
                            {
                                printf("Quit Program...\n");
                                break;
                            }

                            else if (input_grasping_width >= 0 && input_grasping_width <= 150)
                            {
                                
                                temp_msg.grasping_width = input_grasping_width;
                                temp_msg.grasping_check = 1;

                                printf("input_suction: %d\n\n", input_grasping_width);
                            }
                            else
                            {
                                printf("Wrong Input, try again.");
                                continue;
                            }
                        }
                        else
                        {
                            printf("Wrong Input, try again.");
                            continue;
                        }
                    }
                    else
                    {
                        printf("Wrong Input, try again.");
                        continue;
                    }
                }

                else
                {
                    printf("Wrong Input, try again.");
                    continue;
                }

                printf("Published Motor Number\n");

                temp_pub_pub.publish(temp_msg);
                
            }
            ros::spinOnce();
        }
    }
    return 0;
}
