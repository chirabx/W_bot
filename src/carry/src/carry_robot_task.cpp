#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <apriltags2_ros/AprilTagDetectionArray.h>
#include <iostream>
#include <cmath>
#include <geometry_msgs/Quaternion.h>
#include <tf2/LinearMath/Quaternion.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Int32.h>
#include <geometry_msgs/Twist.h>
// 【新增】激光雷达消息头文件
#include <sensor_msgs/LaserScan.h>

#include "../include/mini2_arm/mini2_arm.h"

// ======== 新增 TF 相关头文件 ========
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/utils.h>
#include <memory>

Mini2_ARM arm;
using namespace std;

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

// ========== 【新增】激光雷达相关的全局变量 ==========
double front_wall_distance = 0.0;
bool scan_received = false;
// 全局 TF 监听器指针
std::shared_ptr<tf2_ros::Buffer> tfBuffer;
std::shared_ptr<tf2_ros::TransformListener> tfListener;
ros::Publisher g_pub;
// ========== 【新增】订阅激光雷达的回调函数 ==========
void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
{
    // ROS标准中，0弧度代表车头正前方。我们计算0弧度在数组中的索引
    int center_index = (0.0 - msg->angle_min) / msg->angle_increment;
    
    // 取车头正前方左右各几个点求平均值，过滤噪点
    int window = 5; 
    double sum = 0;
    int count = 0;
    
    for (int i = center_index - window; i <= center_index + window; i++) {
        if (i >= 0 && i < msg->ranges.size()) {
            double r = msg->ranges[i];
            if (!std::isinf(r) && !std::isnan(r) && r > 0.1) {
                sum += r;
                count++;
            }
        }
    }
    
    if (count > 0) {
        front_wall_distance = sum / count;
        scan_received = true;
    }
}

// ========== 【新增】基于激光雷达的末端闭环对齐函数 ==========
void align_with_wall(ros::Publisher &pub, double target_dist)
{
    ROS_INFO(">>> [LiDAR Alignment] Starting LiDAR alignment to target distance: %.2fm", target_dist);
    ros::Rate rate(10);
    int timeout = 0;
    int max_timeout = 80; // 最大允许调整8秒，防止死循环

    while (ros::ok() && timeout < max_timeout)
    {
        ros::spinOnce(); 
        
        if (!scan_received) {
            rate.sleep();
            continue;
        }

        double error = front_wall_distance - target_dist;

        if (std::abs(error) <= 0.01) {
            ROS_INFO(">>> [LiDAR Alignment] Success! Current distance: %.3fm", front_wall_distance);
            break;
        }

        geometry_msgs::Twist vel;
        if (error > 0) {
            vel.linear.x = 0.04;  // 前进
        } else {
            vel.linear.x = -0.04; // 后退
        }
        
        pub.publish(vel);
        
        rate.sleep();
        timeout++;
    }

    // 刹车停止
    geometry_msgs::Twist stop_vel;
    stop_vel.linear.x = 0.0;
    pub.publish(stop_vel);
    ROS_INFO(">>> [LiDAR Alignment] Completed.");
}
// ========== 【新增】基于TF的闭环左右横移对齐函数 (左右Y轴) ==========
void align_y_with_tf(ros::Publisher &pub, double target_x, double target_y)
{
    ROS_INFO(">>> [TF Alignment] Starting lateral (Left/Right) alignment...");
    ros::Rate rate(10);
    int timeout = 0;
    int max_timeout = 60; // 最大允许调整6秒

    while (ros::ok() && timeout < max_timeout)
    {
        try
        {
            // 获取当前真实坐标
            geometry_msgs::TransformStamped current_tf = tfBuffer->lookupTransform("map", "base_link", ros::Time(0), ros::Duration(0.1));
            double cur_x = current_tf.transform.translation.x;
            double cur_y = current_tf.transform.translation.y;
            double cur_yaw = tf2::getYaw(current_tf.transform.rotation);

            // 计算全局偏差
            double dx = target_x - cur_x;
            double dy = target_y - cur_y;

            // 将全局偏差转换到小车局部坐标系，重点提取左右方向的偏差 (local_dy)
            double local_dy = -dx * sin(cur_yaw) + dy * cos(cur_yaw);

            // 如果左右误差小于 1cm (0.01m)，说明对齐成功！
            if (std::abs(local_dy) <= 0.01)
            {
                ROS_INFO(">>> [TF Alignment] Success! Lateral error within 1cm.");
                break;
            }

            // 速度控制
            geometry_msgs::Twist vel;
            // 麦轮横移摩擦力大，速度稍微给大一点点，防止卡死不走
            if (local_dy > 0) {
                vel.linear.y = 0.06; // 向左平移
            } else {
                vel.linear.y = -0.06; // 向右平移
            }
            
            pub.publish(vel);
        }
        catch (tf2::TransformException &ex)
        {
            ROS_WARN("TF Error during Y-axis adjustment: %s", ex.what());
        }

        rate.sleep();
        timeout++;
    }

    // 刹车停止
    geometry_msgs::Twist stop_vel;
    stop_vel.linear.x = 0.0;
    stop_vel.linear.y = 0.0;
    pub.publish(stop_vel);
    ROS_INFO(">>> [TF Alignment] Completed.");
}
/*
 * @brief 移动到指定位置
 */

// 1. 前置声明 Move2goal 函数，因为 performRetryLogic 中需要调用它
void Move2goal(MoveBaseClient &ac, double x, double y, double yaw);

// 旋转安全函数：控制小车原地旋转
void Turn_safe_1(ros::Publisher &pub, double angular_z, double distance)
{
    geometry_msgs::Twist vel_msg;
    vel_msg.angular.z = angular_z;
    int count = 0;
    ros::Rate loop_rate(10);
    while (ros::ok() && count < distance)
    {
        pub.publish(vel_msg);
        ros::spinOnce();
        loop_rate.sleep();
        count++;
    }
    // 停下
    vel_msg.angular.z = 0.0;
    pub.publish(vel_msg);
}

void Move_safe(ros::Publisher &pub, double linear_x, double linear_y, double distance)
{
    geometry_msgs::Twist vel_msg;
    vel_msg.linear.x = linear_x;
    vel_msg.linear.y = linear_y;
    int count = 0;
    ros::Rate loop_rate(10);
    while (ros::ok() && count < distance)
    {
        pub.publish(vel_msg);
        ros::spinOnce();
        loop_rate.sleep();
        count++;
    }
    // 停下
    vel_msg.linear.x = 0.0;
    vel_msg.linear.y = 0.0;
    pub.publish(vel_msg);
}

// 2. 添加你提供的重试逻辑函数，注意这里使用的是大写的 Move_safe 和全局的 g_pub
void performRetryLogic(MoveBaseClient &ac, ros::Publisher &pub, double x, double y, double yaw)
{
    ROS_INFO("Executing backward retry logic...");
    Move_safe(pub, -0.05, 0.0, 30); // 向后退 30 步

    ROS_INFO("Rotating to clear obstacles...");
    // 执行左右摇摆来撞开障碍物 (假设 10hz 下)
    Turn_safe_1(pub, 1.0, 10);   // 以 1.0 rad/s 的速度向左旋转 10 步
    Turn_safe_1(pub, -1.0, 20);  // 以 1.0 rad/s 的速度向右旋转 20 步 (撞开障碍物)
    Turn_safe_1(pub, 1.0, 10);   // 向左旋转 10 步回正朝向

    ROS_INFO("Retrying to move to target point (%.3f, %.3f, %.3f)", x, y, yaw);
    Move2goal(ac, x, y, yaw); // 重新发送目标点
}

void Move2goal(MoveBaseClient &ac, double x, double y, double yaw)
{
    tf2::Quaternion quaternion;
    quaternion.setRPY(0, 0, yaw);
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = quaternion.z();
    goal.target_pose.pose.orientation.w = quaternion.w();
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();

    ac.sendGoal(goal);
    ROS_INFO("MoveBase Send Goal! Target: (%.3f, %.3f, %.3f)", x, y, yaw);
    ac.waitForResult();

    // 获取导航状态
    actionlib::SimpleClientGoalState state = ac.getState();

    if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("Navigation succeeded! Starting position fine-tuning...");

        // ========== 定位微调部分 ==========
        if (tfBuffer)
        {
            try
            {
                // 1. 获取实际位姿
                geometry_msgs::TransformStamped tfStamped = tfBuffer->lookupTransform("map", "base_link", ros::Time(0), ros::Duration(1.0));

                double actual_x = tfStamped.transform.translation.x;
                double actual_y = tfStamped.transform.translation.y;
                double actual_yaw = tf2::getYaw(tfStamped.transform.rotation);

                ROS_INFO("Actual Pose - X: %.3f, Y: %.3f, Yaw: %.3f", actual_x, actual_y, actual_yaw);

                // 2. 计算全局偏差
                double delta_x = x - actual_x;
                double delta_y = y - actual_y;
                ROS_INFO("Global Error - dX: %.3f, dY: %.3f", delta_x, delta_y);

                // 3. 转换到机器人局部坐标系
                double local_dx = delta_x * cos(actual_yaw) + delta_y * sin(actual_yaw);  // 前后方向
                double local_dy = -delta_x * sin(actual_yaw) + delta_y * cos(actual_yaw); // 左右方向

                ROS_INFO("Local Error - Forward: %.3f, Left: %.3f", local_dx, local_dy);

                // 4. 误差大于1cm时进行微调
                if (std::abs(local_dx) > 0.01 || std::abs(local_dy) > 0.01)
                {
                    ROS_INFO("Error > 1cm, starting fine-tuning...");

                    // 前后方向微调
                    if (std::abs(local_dx) > 0.01)
                    {
                        double adjust_vx = (local_dx > 0) ? 0.05 : -0.05;
                        // 计算需要的步数：步数 = 距离 / (速度 × 0.1)
                        int step_count = std::min(50, (int)(std::abs(local_dx) / 0.05 * 10)); // 限制最大50步
                        ROS_INFO("Forward adjustment: %.3f m, steps: %d", local_dx, step_count);
                        Move_safe(g_pub, adjust_vx, 0.0, step_count);
                    }

                    // 左右方向微调
                    // 【已修改】左右方向微调 (改为基于 TF 的闭环连续微调)
                    // ==========================================================
                    if (std::abs(local_dy) > 0.01)
                    {
                        ROS_INFO(">>> Starting closed-loop TF lateral adjustment...");
                        ros::Rate rate(10);
                        int timeout = 0;
                        int max_timeout = 60; // 最大允许调整6秒，防止卡死死循环

                        while (ros::ok() && timeout < max_timeout)
                        {
                            try
                            {
                                // 不断获取当前最新位姿
                                geometry_msgs::TransformStamped current_tf = tfBuffer->lookupTransform("map", "base_link", ros::Time(0), ros::Duration(0.1));
                                double cur_x = current_tf.transform.translation.x;
                                double cur_y = current_tf.transform.translation.y;
                                double cur_yaw = tf2::getYaw(current_tf.transform.rotation);

                                // 重新计算实时偏差
                                double dx = x - cur_x;
                                double dy = y - cur_y;
                                double current_local_dy = -dx * sin(cur_yaw) + dy * cos(cur_yaw);

                                // 判断左右误差是否已经小于 1cm
                                if (std::abs(current_local_dy) <= 0.01)
                                {
                                    ROS_INFO(">>> Lateral TF adjustment success! Error within 1cm.");
                                    break;
                                }

                                // 速度控制 (速度稍微给 0.06，克服麦轮横移较大的摩擦力)
                                geometry_msgs::Twist vel;
                                if (current_local_dy > 0) {
                                    vel.linear.y = 0.06; // 向左平移
                                } else {
                                    vel.linear.y = -0.06; // 向右平移
                                }
                                g_pub.publish(vel);
                            }
                            catch (tf2::TransformException &ex)
                            {
                                ROS_WARN("TF Error during lateral adjustment: %s", ex.what());
                            }

                            rate.sleep();
                            timeout++;
                        }

                        // 刹车停止
                        geometry_msgs::Twist stop_vel;
                        stop_vel.linear.x = 0.0;
                        stop_vel.linear.y = 0.0;
                        g_pub.publish(stop_vel);
                    }
                    // ==========================================================

                    ROS_INFO("Fine-tuning completed!");
                }
                else
                {
                    ROS_INFO("Error within 1cm, no adjustment needed.");
                }
            }
            catch (tf2::TransformException &ex)
            {
                ROS_WARN("Failed to get TF for actual pose, skipping adjustment: %s", ex.what());
            }
        }
        else
        {
            ROS_WARN("TF buffer not available, skipping adjustment!");
        }
        // ========== 微调结束 ==========
    }
    // ========== 失败重试逻辑 ==========
    else if (state == actionlib::SimpleClientGoalState::ABORTED)
    {
        ROS_WARN("Navigation aborted - possibly due to obstacles or path planning failure");
        // 调用重试逻辑，传入全局定义的发布者 g_pub
        performRetryLogic(ac, g_pub, x, y, yaw);
    }
    else
    {
        ROS_WARN("Navigation failed with state: %s", state.toString().c_str());
    }
}

// 仅执行基础导航，不包含微调和重试逻辑
void Move1goal(MoveBaseClient &ac, double x, double y, double yaw)
{
    // 1. 根据传入的 yaw (弧度) 计算四元数
    tf2::Quaternion quaternion;
    quaternion.setRPY(0, 0, yaw);

    // 2. 构建 move_base 的目标点数据结构
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = quaternion.z();
    goal.target_pose.pose.orientation.w = quaternion.w();
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();

    // 3. 发送目标点
    ac.sendGoal(goal);
    ROS_INFO("move1goal: Sending base goal! Target: (%.3f, %.3f, %.3f)", x, y, yaw);

    // 4. 阻塞等待导航完成
    ac.waitForResult();

    // 5. 打印最终的导航状态日志
    actionlib::SimpleClientGoalState state = ac.getState();
    if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("move1goal: Navigation reached target point successfully.");
    }
    else
    {
        ROS_WARN("move1goal: Navigation finished with state: %s", state.toString().c_str());
    }
}

int tagid = 0;

void tagDetectionsCallback(const apriltags2_ros::AprilTagDetectionArray::ConstPtr &msg)
{
    for (const auto &detection : msg->detections)
    {
        if (detection.id.size() == 1 && detection.id[0] == 1)
        {
            tagid = 1;
        }
        else if (detection.id.size() == 1 && detection.id[0] == 2)
        {
            tagid = 2;
        }
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "carry_robot_mini2");
    ros::NodeHandle nh;

    // ========== 初始化 TF 监听器 ==========
    tfBuffer = std::make_shared<tf2_ros::Buffer>();
    tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer);

    g_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    ros::Subscriber tag_sub = nh.subscribe("/tag_detections", 1000, tagDetectionsCallback);
    // 【新增】订阅雷达数据，如果话题叫 /scan_filtered 可以修改这里
    ros::Subscriber scan_sub = nh.subscribe("/scan", 10, scanCallback);
    MoveBaseClient ac("move_base", true);
    ac.waitForServer();

    double grab_desk_x = 0.0; // 桌子x坐标
    double grab_desk_y = 0.0; // 桌子y坐标

    double tag1_put_x = 0.0; // 物块1放置区x坐标
    double tag1_put_y = 0.0; // 物块1放置区y坐标
    double tag2_put_x = 0.0; // 物块2放置区x坐标
    double tag2_put_y = 0.0; // 物块2放置区y坐标

    double offset_left = 0.1;  // 左偏移量
    double offset_right = 0.1; // 右偏移量

    nh.getParam("carry_robot_task_node/grab_desk_x", grab_desk_x);
    nh.getParam("carry_robot_task_node/grab_desk_y", grab_desk_y);

    nh.getParam("carry_robot_task_node/tag1_put_x", tag1_put_x);
    nh.getParam("carry_robot_task_node/tag1_put_y", tag1_put_y);
    nh.getParam("carry_robot_task_node/tag2_put_x", tag2_put_x);
    nh.getParam("carry_robot_task_node/tag2_put_y", tag2_put_y);

    nh.getParam("carry_robot_task_node/offset_length", offset_left);
    nh.getParam("carry_robot_task_node/offset_right", offset_right);

    char portname[20];
    sprintf(portname, "/dev/arm");
    if (!arm.init(portname, 115200))
    {
        ROS_ERROR("Failed to initialize arm at robot startup!");
        return 1; // 初始化失败则退出，防止后续盲目运行
    }

   
    ROS_INFO("Robot startup: Moving arm to initial position...");
    int release_pos[3] = {0, 6000, 0};
    arm.armSetAbsSteps(release_pos);

     // 等机械臂到达初始位置（新速度下约 1.5s）
    ros::Duration(2.0).sleep();
    ROS_INFO("Arm reached initial position. Starting robot movement.");
    arm.close();

    // reset
    // Move_safe(g_pub, 0.1, 0.0, 10);
    // Move_safe(g_pub, 0.0, 0.5, 60);
    // Move_safe(g_pub, 0.5, 0.0, 60);
    // 导航至桌子左侧前
    Move2goal(ac, 2.16, 0.11, -0.04); // jiao du=0 y=0.11 0.09  0.05 0.08 x=2.12
    system("roslaunch carry print_id.launch");

    ROS_INFO("%d", tagid);
    // 等待tag识别
    ros::Rate rate(10);
    while (ros::ok() && tagid == 0)
    {
        ros::spinOnce();
        rate.sleep();
    }
    if (tagid == 1) // 如果识别到为一号物块
    {
        ROS_INFO("Grab the tag1");
        Move_safe(g_pub, -0.5, 0.0, 10); // 后退30cm
        //Move1goal(ac, 2.20, 1.5, 1.57);//导航至左边位置
        //ros::Duration(1.0).sleep();
        Move2goal(ac, tag1_put_x, tag1_put_y, 1.57); // 1.57
        // Move_safe(pub, 0.0, 0.1, 10); // 左移10cm
        // 【新增】1. TF辅助左右横移微调 (目标点为tag1)
        align_y_with_tf(g_pub, tag1_put_x, tag1_put_y);
        // 【新增】雷达辅助微调（目标距离 0.55m，请根据实际情况修改）
        align_with_wall(g_pub, 0.55);
        system("roslaunch carry arm_put.launch");
        // Move_safe(pub, 0.0, -0.1, 30); // 右移30cm
        // 导航至二号物块前并抓取
        Move2goal(ac, 2.20, 0.12, 0); // 2.12,0.13  2.20 0.12
        ROS_INFO("Grab the tag2");
        system("roslaunch carry print_id.launch");
        Move_safe(g_pub, -0.5, 0.0, 10); // 后退30cm
        // Move1goal(ac, 2.20, 1.6, 1.57);//导航至左边位置
        ros::Duration(1.0).sleep();
        // Move_safe(pub, 0, 0.1, 20); // 左移20cm

        // 导航至二号物块放置区并放置
        Move2goal(ac, tag2_put_x, tag2_put_y, 1.57);
        // Move_safe(pub, 0.0, 0.1, 10); // 左移10cm
        // 【新增】1. TF辅助左右横移微调 (目标点为tag2)
        align_y_with_tf(g_pub, tag2_put_x, tag2_put_y);
        // 【新增】雷达辅助微调（目标距离 0.55m，请根据实际情况修改）
        align_with_wall(g_pub, 0.55);
        system("roslaunch carry arm_put.launch");
        Move_safe(g_pub, -0.5, 0.0, 10); // 后退30cm
        // Move_safe(pub, 0.0, -0.1, 30); // 右移30cm
    }

    else if (tagid == 2) // 如果识别到为二号物块
    {
        ROS_INFO("Grab the tag2");
        Move_safe(g_pub, -0.5, 0.0, 10); // 后退30cm
        // Move1goal(ac, 2.20, 1.6, 1.57);//导航至左边位置  

        ros::Duration(1.0).sleep(); 
        // 导航至二号物块放置区并放置
        Move2goal(ac, tag2_put_x, tag2_put_y, 1.57);
        // Move_safe(pub, 0.0, 0.1, 10); // 左移10cm
        // 【新增】1. TF辅助左右横移微调 (目标点为tag2)
        align_y_with_tf(g_pub, tag2_put_x, tag2_put_y);
        // 【新增】雷达辅助微调（目标距离 0.55m，请根据实际情况修改）
        align_with_wall(g_pub, 0.55);
        system("roslaunch carry arm_put.launch");
        Move_safe(g_pub, -0.5, 0.0, 10); // 后退30cm
        // Move_safe(pub, 0.0, -0.1, 30); // 右移30cm

        // 导航至一号物块前并抓取
        Move2goal(ac, 2.16, 0.08, 0); // y=0.13,0.10    2.12 0.07 0.09
        ROS_INFO("Grab the tag1");
        system("roslaunch carry print_id.launch");
        Move_safe(g_pub, -0.5, 0.0, 10); // 后退30cm
        
        // Move1goal(ac, 2.20, 1.5, 1.57);//导航至左边位置
        //ros::Duration(1.0).sleep();
        // Move_safe(pub, 0, 0.1, 20); // 左移20cm

        // 导航至一号物块放置区并放置
        Move2goal(ac, tag1_put_x, tag1_put_y, 1.57);
        // Move_safe(pub, 0.0, 0.1, 10); // 左移10cm
        // 【新增】1. TF辅助左右横移微调 (目标点为tag1)
        align_y_with_tf(g_pub, tag1_put_x, tag1_put_y);
        // 【新增】雷达辅助微调（目标距离 0.55m，请根据实际情况修改）
        align_with_wall(g_pub, 0.55); 
        system("roslaunch carry arm_put.launch");
        Move_safe(g_pub, -0.5, 0.0, 10); // 后退30cm
        // Move_safe(pub, 0.0, -0.1, 30); // 右移30cm
    }


    // 返回出发点
    Move2goal(ac, 0.10, 0.10, 0); //x=0.05 y=0.05
    ROS_INFO("Starting arm coordinate reset process to (0, 0, 0)...");
    if (arm.init(portname, 115200)) // 重新打开之前关闭的串口
    {
        //arm.armSetValve(true);  // 打开气阀（确保松开夹爪/气吸）
        //arm.armSetPump(false);  // 关闭气泵

        int reset_coords[3] = {0, 0, 0};
        arm.armSetAbsSteps(reset_coords); // 驱动机械臂移动到绝对坐标 (0, 0, 0)
        
        ros::Duration(2.0).sleep();       // 延时等待机械臂移动到位
        arm.close();                      // 安全关闭串口
        ROS_INFO("Arm coordinate reset to (0,0,0) completed.");
    }
    else
    {
        ROS_ERROR("Failed to re-initialize arm for coordinate reset!");
    }
    // Move_safe(g_pub, 0.0, -0.5, 10);
    // Move_safe(g_pub, -0.5, 0.0, 10);//3Move_safe0
    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("Back !!!!");
    }
    else
    {
        ROS_WARN("The Goal Planning Failed for some reason");
    }
}
