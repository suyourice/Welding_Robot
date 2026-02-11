#include <ros/ros.h>

#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>

#include <opencv2/opencv.hpp>

class RedLineToPathVideo
{
public:
  explicit RedLineToPathVideo(ros::NodeHandle& nh)
  : nh_(nh)
  {
    // --- modo video ---
    nh_.param<bool>("use_video_file", use_video_file_, true);
    nh_.param<std::string>("video_path", video_path_, std::string(""));
    nh_.param<double>("video_fps", video_fps_, 30.0);
    nh_.param<bool>("loop", loop_, true);

    nh_.param<std::string>("frame_id", frame_id_, "camera_optical_frame");
    nh_.param<double>("assumed_depth_m", assumed_depth_m_, 0.6);

    nh_.param<int>("step_u", step_u_, 6);
    nh_.param<int>("min_red_pixels", min_red_pixels_, 25);

    // HSV thresholds para rojo (OpenCV: H 0..179, S/V 0..255)
    nh_.param<int>("h1_low",  h1_low_,  0);
    nh_.param<int>("h1_high", h1_high_, 10);
    nh_.param<int>("h2_low",  h2_low_,  170);
    nh_.param<int>("h2_high", h2_high_, 179);
    nh_.param<int>("s_low",   s_low_,   80);
    nh_.param<int>("v_low",   v_low_,   80);

    nh_.param<int>("roi_x", roi_x_, 0);
    nh_.param<int>("roi_y", roi_y_, 0);
    nh_.param<int>("roi_w", roi_w_, 0);
    nh_.param<int>("roi_h", roi_h_, 0);

    nh_.param<int>("morph_ksize", morph_ksize_, 5);

    // Intrínsecos default para modo video 

    nh_.param<double>("fx", fx_, 600.0);
    nh_.param<double>("fy", fy_, 600.0);

    // Publishers
    path_pub_   = nh_.advertise<nav_msgs::Path>("weld_path", 1);
    marker_pub_ = nh_.advertise<visualization_msgs::Marker>("weld_points_marker", 1);

    if (!use_video_file_) {
      ROS_ERROR("Este nodo está configurado para modo video. Pon use_video_file:=true.");
      ros::shutdown();
      return;
    }

    if (video_path_.empty()) {
      ROS_ERROR("Parametro ~video_path vacío. Ej: _video_path:=$(env HOME)/videos/red_line.mp4");
      ros::shutdown();
      return;
    }

    if (!cap_.open(video_path_)) {
      ROS_ERROR("No pude abrir el video: %s", video_path_.c_str());
      ros::shutdown();
      return;
    }

    double fps_file = cap_.get(cv::CAP_PROP_FPS);
    double fps_use = (fps_file > 1.0 && fps_file < 240.0) ? fps_file : video_fps_;
    double period = 1.0 / std::max(1.0, fps_use);
    timer_ = nh_.createTimer(ros::Duration(period), &RedLineToPathVideo::onTimer, this);
    ROS_INFO("Using FPS: %.2f", fps_use);


    ROS_INFO("RedLineToPathVideo ready. Reading: %s", video_path_.c_str());
  }

private:
  void onTimer(const ros::TimerEvent&)
  {
    if (!cap_.isOpened()) return;

    cv::Mat bgr;
    if (!cap_.read(bgr) || bgr.empty()) {
      if (loop_) {
        ROS_WARN_THROTTLE(2.0, "End of video. Looping...");
        cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
        return;
      } else {
        ROS_WARN("End of video. Stopping.");
        ros::shutdown();
        return;
      }
    }

    // Completa intrínsecos dependientes del tamaño (cx, cy) una sola vez
    if (!have_size_intrinsics_) {
      cx_ = bgr.cols / 2.0;
      cy_ = bgr.rows / 2.0;
      have_size_intrinsics_ = true;
      ROS_INFO("Image size: %dx%d -> cx=%.1f cy=%.1f (fx=%.1f fy=%.1f)",
               bgr.cols, bgr.rows, cx_, cy_, fx_, fy_);
    }

    processFrame(bgr);
  }

  void processFrame(const cv::Mat& bgr_full)
  {
    // ROI
    cv::Rect roi(0, 0, bgr_full.cols, bgr_full.rows);
    if (roi_w_ > 0 && roi_h_ > 0) {
      roi = cv::Rect(roi_x_, roi_y_, roi_w_, roi_h_) & cv::Rect(0, 0, bgr_full.cols, bgr_full.rows);
    }
    cv::Mat bgr = bgr_full(roi);

    // 1) BGR -> HSV
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

    // 2) Umbral rojo (dos rangos)
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv,
                cv::Scalar(h1_low_, s_low_, v_low_),
                cv::Scalar(h1_high_, 255, 255),
                mask1);
    cv::inRange(hsv,
                cv::Scalar(h2_low_, s_low_, v_low_),
                cv::Scalar(h2_high_, 255, 255),
                mask2);
    mask = mask1 | mask2;

    // 3) Morfología
    int k = std::max(1, morph_ksize_);
    if (k % 2 == 0) k += 1;
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(k, k));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    // 4) Extraer centro por columna (u)
    std::vector<cv::Point> pixels;
    pixels.reserve(mask.cols / std::max(1, step_u_));

    for (int u = 0; u < mask.cols; u += step_u_) {
      int count = 0;
      long sum_v = 0;

      for (int v = 0; v < mask.rows; ++v) {
        if (mask.at<uint8_t>(v, u) > 0) {
          count++;
          sum_v += v;
        }
      }

      if (count >= min_red_pixels_) {
        int v_mean = static_cast<int>(sum_v / count);

        // volver a coords de imagen completa (sumar ROI offset)
        int u_full = u + roi.x;
        int v_full = v_mean + roi.y;
        pixels.emplace_back(u_full, v_full);
      }
    }

    if (pixels.size() < 2) {
      ROS_WARN_THROTTLE(1.0, "Not enough red pixels to form a path.");
      return;
    }

    // 5) Píxel -> 3D (Z constante)
    const ros::Time stamp = ros::Time::now();

    nav_msgs::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = frame_id_;

    visualization_msgs::Marker mk;
    mk.header = path.header;
    mk.ns = "weld_points";
    mk.id = 0;
    mk.type = visualization_msgs::Marker::SPHERE_LIST;
    mk.action = visualization_msgs::Marker::ADD;
    mk.pose.orientation.w = 1.0;
    mk.scale.x = mk.scale.y = mk.scale.z = 0.01;
    mk.color.a = 1.0;
    mk.color.r = 1.0;

    for (const auto& px : pixels) {
      const int u = px.x;
      const int v = px.y;

      const double Z = assumed_depth_m_;
      const double X = (u - cx_) / fx_ * Z;
      const double Y = (v - cy_) / fy_ * Z;

      geometry_msgs::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = X;
      ps.pose.position.y = Y;
      ps.pose.position.z = Z;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);

      geometry_msgs::Point p;
      p.x = X; p.y = Y; p.z = Z;
      mk.points.push_back(p);
    }

    path_pub_.publish(path);
    marker_pub_.publish(mk);
  }

private:
  ros::NodeHandle nh_;
  ros::Publisher path_pub_;
  ros::Publisher marker_pub_;
  ros::Timer timer_;

  // Video
  bool use_video_file_{true};
  std::string video_path_;
  double video_fps_{30.0};
  bool loop_{true};
  cv::VideoCapture cap_;

  std::string frame_id_{"camera_optical_frame"};
  double assumed_depth_m_{0.6};

  // Intrínsecos (dummy)
  double fx_{600.0}, fy_{600.0}, cx_{0.0}, cy_{0.0};
  bool have_size_intrinsics_{false};

  // Detection params
  int step_u_{6};
  int min_red_pixels_{25};

  int h1_low_{0}, h1_high_{10};
  int h2_low_{170}, h2_high_{179};
  int s_low_{80}, v_low_{80};

  int roi_x_{0}, roi_y_{0}, roi_w_{0}, roi_h_{0};
  int morph_ksize_{5};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "weld_line_vision");
  ros::NodeHandle nh("~");
  RedLineToPathVideo node(nh);
  ros::spin();
  return 0;
}
