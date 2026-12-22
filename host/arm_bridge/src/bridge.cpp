// AI-assisted ROS 2 Linux serial bridge. Dry-run is default; ROS build not verified here.
// Subscribe /arm/command [x_mm,y_mm,z_mm,close], publish /arm/status [code,flags,source]
// source: 0 FPGA, 1 simulated bridge, 2 local transport error.
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include "arm_bridge/protocol.hpp"
#include <chrono>
#include <cstdio>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
using namespace std::chrono_literals;
using Msg=std_msgs::msg::Int32MultiArray;
class Bridge : public rclcpp::Node {
    int fd_=-1;
    bool dry_,waiting_=false;
    std::chrono::steady_clock::time_point deadline_{};
    arm_bridge::StatusParser parser_;
    rclcpp::Publisher<Msg>::SharedPtr status_;
    rclcpp::Subscription<Msg>::SharedPtr command_,demo_command_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr simulated_arrival_;
    void emit(int code,int flags,int source){
        Msg m;m.data={code,flags,source};status_->publish(m);
    }
    void open_serial(const std::string &path) {
        fd_=::open(path.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        if(fd_<0)throw std::runtime_error("open serial: "+std::string(std::strerror(errno)));
        termios t{};
        if(tcgetattr(fd_,&t)<0){::close(fd_);fd_=-1;throw std::runtime_error("tcgetattr failed");}
        cfmakeraw(&t);cfsetispeed(&t,B115200);cfsetospeed(&t,B115200);
        t.c_cflag|=CLOCAL|CREAD;t.c_cflag&=~(CSTOPB|CRTSCTS|PARENB);
        t.c_cflag=(t.c_cflag&~CSIZE)|CS8;
        if(tcsetattr(fd_,TCSANOW,&t)<0){::close(fd_);fd_=-1;throw std::runtime_error("tcsetattr failed");}
        tcflush(fd_,TCIOFLUSH);
    }
    void command(const Msg &m){
        if(m.data.size()!=4){emit(4,0,2);return;}
        if(waiting_){emit(3,0,2);return;}
        arm_bridge::Command p;
        try{p=arm_bridge::encode(m.data[0],m.data[1],m.data[2],m.data[3]);}
        catch(const std::invalid_argument&){emit(4,0,2);return;}
        if(dry_){
            // Synthetic transport demo; does not claim FPGA acceptance or IK validation.
            waiting_=true;emit(0,1,1);
            simulated_arrival_=create_wall_timer(500ms,[this](){
                simulated_arrival_->cancel();waiting_=false;emit(5,1,1);
            });
            return;
        }
        auto n=::write(fd_,p.data(),p.size());
        if(n!=static_cast<ssize_t>(p.size())){
            // A partial request will expire in the FPGA parser. No implicit retry.
            emit(7,0,2);RCLCPP_ERROR(get_logger(),"Serial write incomplete");return;
        }
        waiting_=true;deadline_=std::chrono::steady_clock::now()+2s;
    }
    void poll_serial(){
        if(dry_)return;
        std::uint8_t buf[128];
        auto n=::read(fd_,buf,sizeof(buf));
        if(n<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR){
            waiting_=false;emit(7,0,2);return;
        }
        for(ssize_t i=0;i<n;++i){
            if(auto s=parser_.push(buf[i])){
                if(s->code<=4||s->code==6)waiting_=false;
                emit(s->code,s->flags,0);
            }
        }
        if(waiting_&&std::chrono::steady_clock::now()>deadline_){
            waiting_=false;emit(7,0,2);RCLCPP_WARN(get_logger(),"FPGA acknowledgment timeout");
        }
    }
public:
    Bridge():Node("arm_bridge") {
        dry_=declare_parameter<bool>("dry_run",true);
        auto port=declare_parameter<std::string>("port","/dev/ttyUSB0");
        status_=create_publisher<Msg>("/arm/status",10);
        if(!dry_)open_serial(port);
        command_=create_subscription<Msg>("/arm/command",10,[this](const Msg &m){command(m);});
        if(dry_)demo_command_=create_subscription<Msg>("/arm/demo_command",10,[this](const Msg &m){command(m);});
        timer_=create_wall_timer(10ms,[this](){poll_serial();});
        RCLCPP_INFO(get_logger(),"Bridge %s",dry_?"DRY RUN (synthetic statuses)":"REAL HOST UART; not servo UART");
    }
    ~Bridge()override{if(fd_>=0)::close(fd_);}
};
int main(int argc,char **argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Bridge>());}
    catch(const std::exception &e){std::fprintf(stderr,"%s\n",e.what());rclcpp::shutdown();return 1;}
    rclcpp::shutdown();return 0;}
