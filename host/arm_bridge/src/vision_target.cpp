// AI-assisted OPTIONAL vision candidate detector. Publishes only coordinates;
// does not command the robot. A real, fixed-pose calibration must be supplied.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <vector>
using Msg=std_msgs::msg::Int32MultiArray;
class VisionTarget:public rclcpp::Node{
    rclcpp::Publisher<Msg>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
    std::vector<double> H_;
    double z_;
    void handle(const sensor_msgs::msg::Image::ConstSharedPtr &msg){
        if(H_.size()!=9)return;
        try{
            auto img=cv_bridge::toCvShare(msg,"bgr8");
            cv::Mat hsv,mask;cv::cvtColor(img->image,hsv,cv::COLOR_BGR2HSV);
            // Example green-object threshold, not a general ML object detector.
            cv::inRange(hsv,cv::Scalar(35,60,60),cv::Scalar(85,255,255),mask);
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
            double best=300;int idx=-1;
            for(std::size_t i=0;i<contours.size();++i){
                double a=cv::contourArea(contours[i]);if(a>best){best=a;idx=static_cast<int>(i);}
            }
            if(idx<0)return;
            const auto m=cv::moments(contours[idx]);
            if(std::abs(m.m00)<1e-9)return;
            double u=m.m10/m.m00,v=m.m01/m.m00,w=H_[6]*u+H_[7]*v+H_[8];
            if(std::abs(w)<1e-9)return;
            double x=(H_[0]*u+H_[1]*v+H_[2])/w,y=(H_[3]*u+H_[4]*v+H_[5])/w;
            if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z_)||
                std::abs(x)>250||std::abs(y)>250||std::abs(z_)>250)return;
            Msg out;out.data={static_cast<int>(std::lround(x)),static_cast<int>(std::lround(y)),static_cast<int>(std::lround(z_))};
            pub_->publish(out);
        }catch(const std::exception &e){RCLCPP_WARN(get_logger(),"Image processing failed: %s",e.what());}
    }
public:
    VisionTarget():Node("vision_target"){
        H_=declare_parameter<std::vector<double>>("homography_mm",std::vector<double>{});
        z_=declare_parameter<double>("plane_z_mm",0.0);
        pub_=create_publisher<Msg>("/arm/vision_candidate",10);
        sub_=create_subscription<sensor_msgs::msg::Image>("/camera/image_raw",rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Image::ConstSharedPtr m){handle(m);});
        if(H_.size()!=9)RCLCPP_WARN(get_logger(),"No 3x3 pixel-to-mm homography supplied; no targets published.");
    }
};
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<VisionTarget>());rclcpp::shutdown();}
