// AI-assisted ROS 2 demonstration. Only advances on synthetic dry-run statuses.
// This is not a physical autonomous controller; no calibrated collision or feedback checks.
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <array>
#include <vector>
using Msg=std_msgs::msg::Int32MultiArray;
class Waypoints:public rclcpp::Node{
    rclcpp::Publisher<Msg>::SharedPtr pub_,demo_pub_;
    rclcpp::Subscription<Msg>::SharedPtr start_,status_,manual_;
    std::vector<std::array<int,4>> path_;
    std::size_t next_=0;
    bool running_=false;
    void send_next(){
        if(next_==path_.size()){running_=false;RCLCPP_INFO(get_logger(),"Dry-run path completed");return;}
        Msg m;const auto &p=path_[next_++];m.data={p[0],p[1],p[2],p[3]};demo_pub_->publish(m);
    }
public:
    Waypoints():Node("waypoint_demo"){
        pub_=create_publisher<Msg>("/arm/command",10);
        demo_pub_=create_publisher<Msg>("/arm/demo_command",10);
        // Input: [pick_x,pick_y,pick_z,place_x,place_y,place_z], millimeters.
        start_=create_subscription<Msg>("/arm/demo_pick_place",10,[this](const Msg &m){
            if(running_||m.data.size()!=6)return;
            auto p=m.data;
            for(auto v:p)if(v<-250||v>250){RCLCPP_WARN(get_logger(),"Demo coordinate out of range");return;}
            constexpr int lift=30;
            path_={{p[0],p[1],p[2]+lift,0},{p[0],p[1],p[2],0},{p[0],p[1],p[2],1},
                   {p[0],p[1],p[2]+lift,1},{p[3],p[4],p[5]+lift,1},{p[3],p[4],p[5],1},
                   {p[3],p[4],p[5],0},{p[3],p[4],p[5]+lift,0}};
            next_=0;running_=true;send_next();
        });
        manual_=create_subscription<Msg>("/arm/manual",10,[this](const Msg &m){
            if(!running_&&m.data.size()==4)pub_->publish(m);
        });
        status_=create_subscription<Msg>("/arm/status",10,[this](const Msg &m){
            if(!running_||m.data.size()!=3)return;
            if(m.data[2]!=1 || (m.data[0]!=0&&m.data[0]!=5)){
                running_=false;RCLCPP_WARN(get_logger(),"Stopped demo: only synthetic bridge results allowed");return;
            }
            if(m.data[0]==5)send_next();
        });
    }
};
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Waypoints>());rclcpp::shutdown();}
