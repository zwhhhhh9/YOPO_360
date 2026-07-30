#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/common/common.h>
#include <pcl/common/eigen.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Image.h>
#include <pcl_ros/point_cloud.h>
#include <cv_bridge/cv_bridge.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <yaml-cpp/yaml.h>
#include "sensor_simulator.cuh"
#include <chrono>
#include <random>
#include "maps.hpp"

using namespace raycast;

class SensorSimulator {
public:
    SensorSimulator(ros::NodeHandle &nh) : nh_(nh) {
        YAML::Node config = YAML::LoadFile(CONFIG_FILE_PATH);
        ros::NodeHandle private_nh("~");
        private_nh.param("use_leveled_depth", use_leveled_depth_, true);
        // 读取camera参数
        camera = new CameraParams();
        camera->fx = config["camera"]["fx"].as<float>();
        camera->fy = config["camera"]["fy"].as<float>();
        camera->cx = config["camera"]["cx"].as<float>();
        camera->cy = config["camera"]["cy"].as<float>();
        camera->image_width = config["camera"]["image_width"].as<int>();
        camera->image_height = config["camera"]["image_height"].as<int>();
        camera->max_depth_dist = config["camera"]["max_depth_dist"].as<float>();
        camera->normalize_depth = config["camera"]["normalize_depth"].as<bool>();
        if (config["camera"]["panoramic"]) {
            camera->panoramic = config["camera"]["panoramic"].as<bool>();
        }
        if (config["camera"]["vertical_fov_deg"]) {
            camera->vertical_fov_deg = config["camera"]["vertical_fov_deg"].as<float>();
        }
        // ---- multi-camera (quad-pinhole) mode ----
        if (config["camera"]["multicam"] && config["camera"]["multicam"].as<bool>()) {
            camera->multicam = true;
            camera->sub_width = config["camera"]["sub_width"].as<int>();
            if (config["camera"]["sub_hfov_deg"])
                camera->sub_hfov_deg = config["camera"]["sub_hfov_deg"].as<float>();
            std::vector<float> yaws = config["camera"]["cam_yaw_deg"].as<std::vector<float>>();
            camera->num_cams = std::min((int)yaws.size(), (int)CameraParams::kMaxCams);
            for (int i = 0; i < camera->num_cams; ++i)
                camera->cam_yaw_deg[i] = yaws[i];
            // stitched width is derived from the sub-camera layout; overrides image_width above
            camera->image_width = camera->sub_width * camera->num_cams;
            printf("   Multi-camera: %d pinhole sub-cameras x %dpx -> %dx%d depth image\n",
                   camera->num_cams, camera->sub_width, camera->image_width, camera->image_height);
        }
        float pitch = config["camera"]["pitch"].as<float>() * M_PI / 180.0;
        // ERP / yaw-locked: camera frame coincides with body frame; ignore pitch offset.
        if (camera->panoramic) pitch = 0.0f;
        quat_bc = Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY());
        ROS_INFO("Depth frame: %s",
                 use_leveled_depth_ ? "gravity-leveled (yaw only)" : "body attitude");

        // 读取lidar参数
        lidar = new LidarParams();
        lidar->vertical_lines = config["lidar"]["vertical_lines"].as<int>();
        lidar->vertical_angle_start = config["lidar"]["vertical_angle_start"].as<float>();
        lidar->vertical_angle_end = config["lidar"]["vertical_angle_end"].as<float>();
        lidar->horizontal_num = config["lidar"]["horizontal_num"].as<int>();
        lidar->horizontal_resolution = config["lidar"]["horizontal_resolution"].as<float>();
        lidar->max_lidar_dist = config["lidar"]["max_lidar_dist"].as<float>();

        render_lidar = config["render_lidar"].as<bool>();
        render_depth = config["render_depth"].as<bool>();
        float depth_fps = config["depth_fps"].as<float>();
        private_nh.param("depth_fps", depth_fps, depth_fps);
        const bool supported_depth_fps =
            std::abs(depth_fps - 15.0f) < 1e-3f ||
            std::abs(depth_fps - 33.0f) < 1e-3f ||
            std::abs(depth_fps - 50.0f) < 1e-3f;
        if (!supported_depth_fps) {
            ROS_FATAL(
                "depth_fps must be one of 15, 33 or 50 Hz, got %.3f",
                depth_fps);
            throw std::invalid_argument("invalid depth_fps");
        }
        float lidar_fps = config["lidar_fps"].as<float>();
        depth_pub_duration = ros::Duration(1 / depth_fps);
        lidar_pub_duration = ros::Duration(1 / lidar_fps);
        ROS_INFO("Depth publish target: %.1f Hz", depth_fps);
        
        std::string ply_file = config["ply_file"].as<std::string>();
        std::string odom_topic = config["odom_topic"].as<std::string>();
        std::string depth_topic = config["depth_topic"].as<std::string>();
        std::string mask_topic = config["mask_topic"] ? config["mask_topic"].as<std::string>() : std::string("/depth_mask");
        std::string lidar_topic = config["lidar_topic"].as<std::string>();
        publish_mask_ = camera->panoramic || camera->multicam;

        // 读取地图参数
        bool use_random_map = config["random_map"].as<bool>();
        float resolution = config["resolution"].as<float>();
        int occupy_threshold = config["occupy_threshold"].as<int>();
        pcl_pub = nh.advertise<sensor_msgs::PointCloud2>("mock_map", 1);
        int seed = config["seed"].as<int>();
        private_nh.param("seed", seed, seed);
        int sizeX = config["x_length"].as<int>();
        int sizeY = config["y_length"].as<int>();
        int sizeZ = config["z_length"].as<int>();
        int type = config["maze_type"].as<int>();
        private_nh.param("maze_type", type, type);
        int obstacle_number = config["obstacle_number"].as<int>();
        private_nh.param("obstacle_number", obstacle_number, obstacle_number);
        config["obstacle_number"] = obstacle_number;
        int dynamic_obstacle_number =
            config["dyn_obs"] && config["dyn_obs"]["number"]
                ? config["dyn_obs"]["number"].as<int>()
                : 0;
        private_nh.param(
            "dynamic_obstacle_number",
            dynamic_obstacle_number,
            dynamic_obstacle_number);
        if (config["dyn_obs"])
            config["dyn_obs"]["number"] = dynamic_obstacle_number;
        ROS_INFO(
            "Simulator map seed=%d type=%d static_obstacles=%d dynamic_obstacles=%d",
            seed, type, obstacle_number, dynamic_obstacle_number);
        double scale = 1 / resolution;
        sizeX = sizeX * scale;
        sizeY = sizeY * scale;
        sizeZ = sizeZ * scale;

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        if (use_random_map) {
            printf("1.Generate Random Map... \n");
            mocka::Maps::BasicInfo info;
            info.sizeX      = sizeX;
            info.sizeY      = sizeY;
            info.sizeZ      = sizeZ;
            info.seed       = seed;
            info.scale      = scale;
            info.cloud      = cloud;

            mocka::Maps map;
            map.setParam(config);
            map.setInfo(info);
            map.generate(type);
        }
        else {
            printf("1.Reading Point Cloud %s... \n", ply_file.c_str());
            if (pcl::io::loadPLYFile(ply_file, *cloud) == -1) {
                PCL_ERROR("Couldn't read PLY file \n");
            }
        }
        pcl::toROSMsg(*cloud, output);
        output.header.frame_id = "world";

        std::cout<<"Pointloud size:"<<cloud->points.size()<<std::endl;
        printf("2.Mapping... \n");
        grid_map = new GridMap(cloud, resolution, occupy_threshold);

        // ---- 动态柱子初始化 (仅当 maze_type==2 且配置存在时启用) ----
        n_dyn_obs_ = 0;
        d_dyn_obs_ = nullptr;
        dyn_x_half_ = sizeX / (2.0f * scale);
        dyn_y_half_ = sizeY / (2.0f * scale);
        if (type == 2 && config["dyn_obs"] && config["dyn_obs"]["number"]) {
            int n = config["dyn_obs"]["number"].as<int>();
            if (n > 0) {
                float v_min = config["dyn_obs"]["speed_min"].as<float>();
                float v_max = config["dyn_obs"]["speed_max"].as<float>();
                float h_min = config["dyn_obs"]["height_min"].as<float>();
                float h_max = config["dyn_obs"]["height_max"].as<float>();
                float w_min = config["width_min"].as<float>();
                float w_max = config["width_max"].as<float>();
                std::mt19937 eng(seed + 12345u);
                std::uniform_real_distribution<float> rx(-dyn_x_half_, dyn_x_half_);
                std::uniform_real_distribution<float> ry(-dyn_y_half_, dyn_y_half_);
                std::uniform_real_distribution<float> rv(v_min, v_max);
                std::uniform_real_distribution<float> rh(h_min, h_max);
                std::uniform_real_distribution<float> rw(w_min, w_max);
                std::uniform_real_distribution<float> rang(-(float)M_PI, (float)M_PI);
                h_dyn_obs_.resize(n);
                dyn_vx_.resize(n);
                dyn_vy_.resize(n);
                for (int i = 0; i < n; ++i) {
                    h_dyn_obs_[i].x = rx(eng);
                    h_dyn_obs_[i].y = ry(eng);
                    h_dyn_obs_[i].w = rw(eng);
                    h_dyn_obs_[i].h = rh(eng);
                    float speed = rv(eng);
                    float angle = rang(eng);
                    dyn_vx_[i] = speed * std::cos(angle);
                    dyn_vy_[i] = speed * std::sin(angle);
                }
                cudaMalloc((void**)&d_dyn_obs_, n * sizeof(DynObstacle));
                cudaMemcpy(d_dyn_obs_, h_dyn_obs_.data(), n * sizeof(DynObstacle), cudaMemcpyHostToDevice);
                n_dyn_obs_ = n;
                grid_map->allocateDynMap();
                grid_map->clearDynMap();
                grid_map->stampDynObstacles(d_dyn_obs_, n);
                cudaDeviceSynchronize();
                printf("   Dynamic obstacles: %d pillars, speed=[%.2f,%.2f], h=[%.2f,%.2f]\n",
                       n, v_min, v_max, h_min, h_max);
            }
        }

        next_lidar_pub_time = ros::Time::now();

        // ROS
        image_pub_ = nh_.advertise<sensor_msgs::Image>(depth_topic, 1);
        if (publish_mask_)
            mask_pub_ = nh_.advertise<sensor_msgs::Image>(mask_topic, 1);
        point_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(lidar_topic, 1);
        if (n_dyn_obs_ > 0)
            dyn_obs_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("dyn_obs_markers", 1);
        odom_sub_ = nh_.subscribe(odom_topic, 1, &SensorSimulator::odomCallback, this, ros::TransportHints().tcpNoDelay());
        timer_depth_ = nh_.createTimer(
            depth_pub_duration, &SensorSimulator::timerDepthCallback, this);
        timer_map_   = nh_.createTimer(ros::Duration(1), &SensorSimulator::timerMapCallback, this);
        if (n_dyn_obs_ > 0)
            timer_dyn_viz_ = nh_.createTimer(ros::Duration(0.1), &SensorSimulator::timerDynVizCallback, this);

        last_dyn_update_ = ros::Time(0);

        printf("3.Simulation Ready! \n");
        ros::spin();
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg);

    void renderDepthCallback(const ros::Time stamp);

    void timerDepthCallback(const ros::TimerEvent&);

    void renderLidarCallback(const ros::Time stamp);

    void timerMapCallback(const ros::TimerEvent &);

    void timerDynVizCallback(const ros::TimerEvent &);

    void updateDynObstacles(const ros::Time &now);

private:
    bool render_depth{false};
    bool render_lidar{false};
    bool use_leveled_depth_{true};
    bool pose_ready_{false};
    Eigen::Quaternionf quat;
    Eigen::Quaternionf quat_bc, quat_wc;
    Eigen::Vector3f pos;

    CameraParams* camera;
    LidarParams* lidar;
    GridMap* grid_map;
    sensor_msgs::PointCloud2 output;

    // dynamic obstacles
    std::vector<DynObstacle> h_dyn_obs_;
    std::vector<float> dyn_vx_, dyn_vy_;
    DynObstacle* d_dyn_obs_{nullptr};
    int n_dyn_obs_{0};
    float dyn_x_half_{0.0f}, dyn_y_half_{0.0f};
    ros::Time last_dyn_update_;

    ros::NodeHandle nh_;
    ros::Publisher image_pub_, mask_pub_, point_cloud_pub_;
    ros::Publisher pcl_pub;
    ros::Publisher dyn_obs_pub_;
    bool publish_mask_{false};
    ros::Subscriber odom_sub_;
    ros::Timer timer_depth_, timer_lidar_, timer_map_, timer_dyn_viz_;

    ros::Time latest_odom_stamp_, next_lidar_pub_time;
    ros::Duration depth_pub_duration, lidar_pub_duration;
    double depth_time{0.0}, lidar_time{0.0};
    int depth_count{0}, lidar_count{0};
    // mocka::Maps map;
};



void SensorSimulator::renderDepthCallback(const ros::Time stamp) {
    if (!render_depth)
        return;

    auto start = std::chrono::high_resolution_clock::now();

    cudaMat::SE3<float> T_wc(quat_wc.w(), quat_wc.x(), quat_wc.y(), quat_wc.z(), pos.x(), pos.y(), pos.z());
    cv::Mat depth_image, mask_image;
    renderDepthImage(grid_map, camera, T_wc, depth_image, publish_mask_ ? &mask_image : nullptr, n_dyn_obs_ > 0);

    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    depth_time += elapsed.count();
    depth_count++;

    sensor_msgs::Image ros_image;
    cv_bridge::CvImage cv_image;
    cv_image.header.stamp = stamp;
    cv_image.encoding = sensor_msgs::image_encodings::TYPE_32FC1;
    cv_image.image = depth_image;
    cv_image.toImageMsg(ros_image);
    image_pub_.publish(ros_image);

    if (publish_mask_) {
        sensor_msgs::Image ros_mask;
        cv_bridge::CvImage cv_mask;
        cv_mask.header.stamp = stamp;
        cv_mask.encoding = sensor_msgs::image_encodings::MONO8;
        cv_mask.image = mask_image;
        cv_mask.toImageMsg(ros_mask);
        mask_pub_.publish(ros_mask);
    }
}

void SensorSimulator::timerDepthCallback(const ros::TimerEvent&) {
    if (!pose_ready_)
        return;
    const ros::Time stamp =
        latest_odom_stamp_.isZero() ? ros::Time::now() : latest_odom_stamp_;
    renderDepthCallback(stamp);
}

void SensorSimulator::timerMapCallback(const ros::TimerEvent&) {
    if (pcl_pub.getNumSubscribers() > 0)
        pcl_pub.publish(output);
}

void SensorSimulator::timerDynVizCallback(const ros::TimerEvent&) {
    if (n_dyn_obs_ <= 0 || dyn_obs_pub_.getNumSubscribers() == 0) return;
    // 镜像周期 = 2 * 半边长 (canonical 范围 [-half, +half], 边界处镜像)
    // 显示 5x5 tiles = ±2 个周期, 复制出 25 份/柱子
    const int tile_range = 2;
    const float Lx = 2.0f * dyn_x_half_;
    const float Ly = 2.0f * dyn_y_half_;
    const int n_tiles = (2 * tile_range + 1) * (2 * tile_range + 1);
    visualization_msgs::MarkerArray arr;
    arr.markers.reserve(n_dyn_obs_ * n_tiles);
    ros::Time now = ros::Time::now();
    int marker_id = 0;
    for (int i = 0; i < n_dyn_obs_; ++i) {
        const DynObstacle &o = h_dyn_obs_[i];
        for (int tx = -tile_range; tx <= tile_range; ++tx) {
            // 偶数 tile 直接平移, 奇数 tile 沿边界镜像
            float wx = (tx % 2 == 0) ? (o.x + tx * Lx) : (tx * Lx - o.x);
            for (int ty = -tile_range; ty <= tile_range; ++ty) {
                float wy = (ty % 2 == 0) ? (o.y + ty * Ly) : (ty * Ly - o.y);
                visualization_msgs::Marker m;
                m.header.frame_id = "world";
                m.header.stamp = now;
                m.ns = "dyn_pillars";
                m.id = marker_id++;
                m.type = visualization_msgs::Marker::CUBE;
                m.action = visualization_msgs::Marker::ADD;
                m.pose.position.x = wx;
                m.pose.position.y = wy;
                m.pose.position.z = 0.5f * o.h;
                m.pose.orientation.w = 1.0;
                m.scale.x = o.w;
                m.scale.y = o.w;
                m.scale.z = o.h;
                m.color.r = 1.0f;
                m.color.g = 0.0f;
                m.color.b = 0.0f;
                m.color.a = 1.0f;
                m.lifetime = ros::Duration(0);
                arr.markers.push_back(m);
            }
        }
    }
    dyn_obs_pub_.publish(arr);
}

void SensorSimulator::updateDynObstacles(const ros::Time &now) {
    if (n_dyn_obs_ <= 0) return;
    if (last_dyn_update_.isZero()) { last_dyn_update_ = now; return; }
    float dt = (now - last_dyn_update_).toSec();
    if (dt <= 0.0f) return;
    if (dt > 0.1f) dt = 0.1f;  // 防止暂停后跳变
    last_dyn_update_ = now;
    for (int i = 0; i < n_dyn_obs_; ++i) {
        h_dyn_obs_[i].x += dyn_vx_[i] * dt;
        h_dyn_obs_[i].y += dyn_vy_[i] * dt;
        if (h_dyn_obs_[i].x >  dyn_x_half_) { h_dyn_obs_[i].x =  dyn_x_half_; dyn_vx_[i] = -dyn_vx_[i]; }
        if (h_dyn_obs_[i].x < -dyn_x_half_) { h_dyn_obs_[i].x = -dyn_x_half_; dyn_vx_[i] = -dyn_vx_[i]; }
        if (h_dyn_obs_[i].y >  dyn_y_half_) { h_dyn_obs_[i].y =  dyn_y_half_; dyn_vy_[i] = -dyn_vy_[i]; }
        if (h_dyn_obs_[i].y < -dyn_y_half_) { h_dyn_obs_[i].y = -dyn_y_half_; dyn_vy_[i] = -dyn_vy_[i]; }
    }
    cudaMemcpy(d_dyn_obs_, h_dyn_obs_.data(), n_dyn_obs_ * sizeof(DynObstacle), cudaMemcpyHostToDevice);
    grid_map->clearDynMap();
    grid_map->stampDynObstacles(d_dyn_obs_, n_dyn_obs_);
}

void SensorSimulator::renderLidarCallback(const ros::Time stamp) {
    if (!render_lidar)
        return;

    auto start = std::chrono::high_resolution_clock::now();

    cudaMat::SE3<float> T_wc(quat.w(), quat.x(), quat.y(), quat.z(), pos.x(), pos.y(), pos.z());
    pcl::PointCloud<pcl::PointXYZ> lidar_points;
    renderLidarPointcloud(grid_map, lidar, T_wc, lidar_points, n_dyn_obs_ > 0);
    
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    lidar_time += elapsed.count();
    lidar_count++;
    // std::cout << "生成雷达耗时: " << elapsed.count() << " 秒" << std::endl;

    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(lidar_points, output);
    output.header.stamp = stamp;
    output.header.frame_id = "odom";
    point_cloud_pub_.publish(output);
}

void SensorSimulator::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    quat.x() = msg->pose.pose.orientation.x;
    quat.y() = msg->pose.pose.orientation.y;
    quat.z() = msg->pose.pose.orientation.z;
    quat.w() = msg->pose.pose.orientation.w;
    quat.normalize();

    if (use_leveled_depth_) {
        const float qw = quat.w();
        const float qx = quat.x();
        const float qy = quat.y();
        const float qz = quat.z();
        const float yaw = std::atan2(
            2.0f * (qw * qz + qx * qy),
            1.0f - 2.0f * (qy * qy + qz * qz));
        const Eigen::Quaternionf quat_wl(
            Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()));
        quat_wc = quat_wl * quat_bc;
        ROS_INFO_THROTTLE(2.0, "Leveled depth enabled: yaw=%.1f deg",
                          yaw * 180.0f / M_PI);
    } else {
        quat_wc = quat * quat_bc;
    }

    pos.x() = msg->pose.pose.position.x;
    pos.y() = msg->pose.pose.position.y;
    pos.z() = msg->pose.pose.position.z;
    latest_odom_stamp_ = msg->header.stamp;
    pose_ready_ = true;

    ros::Time tnow = ros::Time::now();

    // 避免仿真odom消息中断，导致时间差太大
    if (fabs((tnow - next_lidar_pub_time).toSec()) > 10 * lidar_pub_duration.toSec())
        next_lidar_pub_time = tnow;

    updateDynObstacles(tnow);

    if (tnow >= next_lidar_pub_time){
        next_lidar_pub_time += lidar_pub_duration;
        renderLidarCallback(msg->header.stamp);
    }
    ros::Duration render_duration = ros::Time::now() - tnow;
    if (render_duration > depth_pub_duration || render_duration > lidar_pub_duration){
        // Performance reference: should take < 1 ms on 3060 GPU & Ubuntu 20.04
        ROS_WARN("Current Rendering time: %.2f ms, delay too much!", 1000 * render_duration.toSec());
        std::cout << "Average Depth Rendering time: " << (depth_time / (depth_count + 1e-8)) * 1000 << " ms" << std::endl;
        std::cout << "Average Lidar Rendering time: " << (lidar_time / (lidar_count + 1e-8)) * 1000 << " ms" << std::endl;
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "sensor_simulator_node");
    ros::NodeHandle nh;

    SensorSimulator sensor_simulator(nh);
    return 0;
}
