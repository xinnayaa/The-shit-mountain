#include <ros/ros.h>
#include <std_msgs/String.h>
#include <qq_msgs/Carry.h>

int main(int argc, char *argv[])
{
    ros::init(argc,argv,"chao_node");
    printf("芋圆糯塔塔开！\n");

    ros::NodeHandle nh;
    ros::Publisher pub = nh.advertise<qq_msgs::Carry>("fight",10);

    ros::Rate loop_rate(10);

    while (ros::ok())
    {
        printf("开始刷屏00\n");
        qq_msgs::Carry msg;
        msg.grade= "王者";
        msg.star = 50;
        msg.data = "带飞";
        pub.publish(msg);
        loop_rate.sleep();
    }
    
    return 0;
}



