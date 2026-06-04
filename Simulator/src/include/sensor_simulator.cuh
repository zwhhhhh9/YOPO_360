#ifndef CUDA_UTILS_CUH
#define CUDA_UTILS_CUH

#include <cuda_runtime.h>
#include "cuda_toolkit/se3.cuh"
#include <cmath>
#include <vector>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <pcl/common/common.h> // For pcl::getMinMax3D
#include <pcl/point_cloud.h>   // For pcl::PointCloud
#include <pcl/point_types.h>   // For pcl::PointXYZ
#include <chrono>

namespace raycast
{
    struct Vector3f
    {
        float x, y, z;
        __device__ __host__ Vector3f() : x(0.0f), y(0.0f), z(0.0f) {}
        __device__ __host__ Vector3f(float x_val, float y_val, float z_val)
            : x(x_val), y(y_val), z(z_val) {}
    };

    struct Vector3i
    {
        int x, y, z;
        __device__ __host__ Vector3i() : x(0), y(0), z(0) {}
        __device__ __host__ Vector3i(int x_val, int y_val, int z_val)
            : x(x_val), y(y_val), z(z_val) {}
    };

    struct CameraParams
    {
        float fx = 80.0f; // focal length x
        float fy = 80.0f; // focal length y
        float cx = 80.0f; // principal point x (image center)
        float cy = 45.0f; // principal point y (image center)
        int image_width = 160;
        int image_height = 90;
        float max_depth_dist{20};
        bool normalize_depth{false};
        // ---- ERP panorama mode (Omni-D) ----
        // If panoramic=true, fx/fy/cx/cy are ignored. Ray direction in camera frame is:
        //   yaw   = M_PI - (u + 0.5) / W * 2*M_PI
        //   pitch = M_PI/2 - (v + 0.5) / H * (vertical_fov_deg * M_PI/180)
        //   d_c   = (cos(pitch)*cos(yaw),  cos(pitch)*sin(yaw),  sin(pitch))   // body NWU: x fwd, y left, z up
        // Depth is the radial distance along d_c (not the pinhole depth-along-x).
        bool panoramic{false};
        float vertical_fov_deg{60.0f};
        // ---- Multi-camera mode (rectilinear pinhole / 小孔成像, NO distortion) ----
        // If multicam=true (and panoramic=false), the image is a horizontal concatenation of
        // num_cams pinhole sub-images, each sub_width wide (image_width = sub_width * num_cams).
        // Each sub-image is a true perspective pinhole (straight lines stay straight) with shared
        // intrinsics fx/fy/cx/cy (cx≈sub_width/2, cy≈image_height/2; 90° HFOV -> fx=sub_width/2).
        // Sub-camera k looks along body-frame yaw cam_yaw_deg[k] (about +z; 0=forward/+x,
        // +90=left/+y, -90=right/-y, 180=back/-x). Column order is left→front→right→back
        // (e.g. cam_yaw_deg = {90,0,-90,-180}). Depth is the pinhole z-depth along each
        // sub-camera's optical axis. (vertical_fov_deg / sub_hfov_deg are NOT used in this mode.)
        static const int kMaxCams = 8;
        bool multicam{false};
        int sub_width{256};
        int num_cams{4};
        float sub_hfov_deg{90.0f};  // unused in pinhole multicam (kept for config compatibility)
        float cam_yaw_deg[kMaxCams] = {90.0f, 0.0f, -90.0f, -180.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    };

    struct LidarParams
    {
        int vertical_lines = 16;            // 纵向16线
        float vertical_angle_start = -15.0; // 起始垂直角度
        float vertical_angle_end = 15.0;    // 结束垂直角度
        int horizontal_num = 360;           // 水平360点
        float horizontal_resolution = 1.0;  // 水平分辨率为1度
        float max_lidar_dist{50};
    };

    // 动态柱子: 中心 (x,y), z 范围 [0, h], 正方形横截面边长 w。位置在 canonical 范围内运动，
    // 通过 GridMap 的 symmetricIndex 镜像逻辑自动复制到整个地图。
    struct DynObstacle
    {
        float x, y;
        float w;
        float h;
    };

    class GridMap
    {
        public:
            GridMap(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, float resolution, int occupy_threshold);
            ~GridMap() {};
            void freeGridMap() {cudaFree(map_cuda_); if (dyn_map_cuda_) cudaFree(dyn_map_cuda_);}
            __host__ __device__ Vector3i Pos2Vox(const Vector3f &pos);
            __host__ __device__ Vector3f Vox2Pos(const Vector3i &vox);
            __host__ __device__ int Vox2Idx(const Vector3i &vox);
            __host__ __device__ Vector3i Idx2Vox(int idx);
            __device__ int symmetricIndex(int index, int length);
            __device__ int mapQuery(const Vector3f &pos);
            __device__ int mapQueryWithDyn(const Vector3f &pos);

            // 动态柱子占据栅格 (与静态地图同尺寸; 每帧 clear + stamp)
            void allocateDynMap();
            void clearDynMap();   // cudaMemset 0
            void stampDynObstacles(const DynObstacle *d_obs, int n_obs);  // 启动 kernel 写入
            __host__ __device__ float getResolution() const { return resolution_; }
            __host__ __device__ int getGridSizeX() const { return grid_size_x_; }
            __host__ __device__ int getGridSizeY() const { return grid_size_y_; }
            __host__ __device__ int getGridSizeZ() const { return grid_size_z_; }
            __host__ __device__ int getGridTotal() const { return grid_size_x_ * grid_size_y_ * grid_size_z_; }

            float raycast_step_; // raycast step
        private:
            // map param
            int *map_cuda_;
            unsigned char *dyn_map_cuda_{nullptr};
            int dyn_map_total_{0};
            float resolution_;                                           // grid resolution
            float origin_x_, origin_y_, origin_z_;                       // origin coordinates
            int grid_size_x_, grid_size_y_, grid_size_z_, grid_size_yz_; // grid sizes
            int occupy_threshold_;                                        // occupancy threshold
    };

    __global__ void cameraRaycastKernel(float *depth_values, unsigned char *mask_values, GridMap grid_map, CameraParams camera_param, cudaMat::SE3<float> T_wc, bool use_dyn);
    __global__ void lidarRaycastKernel(Vector3f* point_values, GridMap grid_map, LidarParams lidar_param, cudaMat::SE3<float> T_wc, bool use_dyn);

    void renderDepthImage(GridMap *grid_map, CameraParams *camera_param, cudaMat::SE3<float>& T_wc, cv::Mat &depth_image, cv::Mat *mask_image = nullptr, bool use_dyn = false);
    void renderLidarPointcloud(GridMap *grid_map, LidarParams *lidar_param, cudaMat::SE3<float>& T_wc, pcl::PointCloud<pcl::PointXYZ>& lidar_points, bool use_dyn = false);
}
#endif // CUDA_UTILS_CUH
