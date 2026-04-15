#include <ros/ros.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <tf/tf.h>
#include <cmath>


class RvizGoalToPx4
{
public:
    RvizGoalToPx4(void)
    {
        ros::NodeHandle pnh("~");

        pnh.param("target_z", target_z_, 2.0);
        pnh.param("reach_tolerance", reach_tolerance_, 0.3);
        pnh.param("publish_rate", publish_rate_, 20.0);

        state_sub_ = nh_.subscribe("mavros/state", 10, &RvizGoalToPx4::stateCb, this);
        goal_sub_  = nh_.subscribe("/planning/pos_cmd", 10, &RvizGoalToPx4::goalCb, this);
        pose_sub_  = nh_.subscribe("mavros/local_position/pose", 10, &RvizGoalToPx4::poseCb, this);

        sp_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 10);

        arming_client_   = nh_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
        set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

        target_pose_.pose.orientation = tf::createQuaternionMsgFromYaw(0.0);
    }

    void run(void)
    {
        ros::Rate rate(publish_rate_);

        // 1) 等待 FCU 连接
        while (ros::ok() && !current_state_.connected)
        {
            ros::spinOnce();
            rate.sleep();
        }

        ROS_INFO("FCU connected.");

        // 2) 若已有当前位姿，就先原地起飞到固定高度
        if (have_current_pose_)
        {
            target_pose_ = current_pose_;
            target_pose_.pose.position.z = target_z_;
        }
        else
        {
            target_pose_.header.frame_id = "map";
            target_pose_.pose.position.x = 0.0;
            target_pose_.pose.position.y = 0.0;
            target_pose_.pose.position.z = target_z_;
            target_pose_.pose.orientation = tf::createQuaternionMsgFromYaw(0.0);
        }

        // 3) 先预热发送一段 setpoint，再切 OFFBOARD
        for (int i = 0; ros::ok() && i < 100; ++i)
        {
            publishTarget();
            ros::spinOnce();
            rate.sleep();
        }

        mavros_msgs::SetMode offb_set_mode;
        offb_set_mode.request.custom_mode = "OFFBOARD";

        mavros_msgs::CommandBool arm_cmd;
        arm_cmd.request.value = true;

        ros::Time last_request = ros::Time::now();
        bool already_reported_reached = false;

        while (ros::ok())
        {
            if (current_state_.mode != "OFFBOARD" &&
                (ros::Time::now() - last_request > ros::Duration(2.0)))
            {
                if (set_mode_client_.call(offb_set_mode) && offb_set_mode.response.mode_sent)
                {
                    ROS_INFO("OFFBOARD enabled.");
                }
                last_request = ros::Time::now();
            }
            else if (!current_state_.armed &&
                     (ros::Time::now() - last_request > ros::Duration(2.0)))
            {
                if (arming_client_.call(arm_cmd) && arm_cmd.response.success)
                {
                    ROS_INFO("Vehicle armed.");
                }
                last_request = ros::Time::now();
            }

            publishTarget();

            if (have_current_pose_ && have_goal_)
            {
                double dx = current_pose_.pose.position.x - target_pose_.pose.position.x;
                double dy = current_pose_.pose.position.y - target_pose_.pose.position.y;
                double dz = current_pose_.pose.position.z - target_pose_.pose.position.z;
                double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                if (dist < reach_tolerance_)
                {
                    if (!already_reported_reached)
                    {
                        ROS_INFO("Goal reached.");
                        already_reported_reached = true;
                    }
                }
                else
                {
                    already_reported_reached = false;
                }
            }

            ros::spinOnce();
            rate.sleep();
        }
    }

private:
    ros::NodeHandle nh_;

    ros::Subscriber state_sub_;
    ros::Subscriber goal_sub_;
    ros::Subscriber pose_sub_;

    ros::Publisher sp_pub_;
    ros::Publisher vel_pub_;

    ros::ServiceClient arming_client_;
    ros::ServiceClient set_mode_client_;

    mavros_msgs::State current_state_;
    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::PoseStamped target_pose_;

    bool have_current_pose_ = false;
    bool have_goal_ = false;

    double target_z_ = 2.0;
    double reach_tolerance_ = 0.3;
    double publish_rate_ = 20.0;

    void stateCb(const mavros_msgs::State::ConstPtr& msg)
    {
        current_state_ = *msg;
    }

    void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg)
    {
        current_pose_ = *msg;
        have_current_pose_ = true;
    }


    void goalCb(const quadrotor_msgs::PositionCommand::ConstPtr& msg)
    {
        target_pose_.header = msg->header;
        target_pose_.pose.position.x = msg->position.x;
        target_pose_.pose.position.y = msg->position.y;
        target_pose_.pose.position.z = msg->position.z + target_z_;

        double yaw = msg->yaw;
        target_pose_.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);

        have_goal_ = true;

        ROS_INFO("New goal: x=%.2f, y=%.2f, z=%.2f, yaw=%.2f deg",
                 target_pose_.pose.position.x,
                 target_pose_.pose.position.y,
                 target_pose_.pose.position.z,
                 yaw * 180.0 / M_PI);
    }

    void publishTarget()
    {
        target_pose_.header.stamp = ros::Time::now();
        if (target_pose_.header.frame_id.empty())
        {
            target_pose_.header.frame_id = "map";
        }
        sp_pub_.publish(target_pose_);
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "rviz_goal_to_px4");
    RvizGoalToPx4 node;
    node.run();
    return 0;
}
