#include <ros/ros.h>
#include<std_msgs/String.h>


int main(int argc, char *argv[])
{
    ros::init(argc,argv,"yao_node");
    printf("我可是重量级的！\n");

    ros::NodeHandle nh;
    ros::Publisher pub = nh.advertise<std_msgs::String>("follow",10);

    ros::Rate loop_rate(10);

    while (ros::ok())
    {
        printf("只会保护giegie\n");
        std_msgs::String msg;
        msg.data = "带飞ni";
        pub.publish(msg);
        loop_rate.sleep();
    }
    
    return 0;
}



