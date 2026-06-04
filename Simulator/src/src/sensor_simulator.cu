#include "sensor_simulator.cuh"

namespace raycast
{   
    GridMap::GridMap(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, float resolution, int occupy_threshold = 1){
        const float epsilon = 0.001f;   // 避免数值误差导致 (1)建图空行 (2)边缘点被忽略
        Eigen::Vector4f min_pt, max_pt;
        pcl::getMinMax3D(*cloud, min_pt, max_pt);
        float length = max_pt(0) - min_pt(0) + 2 * epsilon;  // 保证各个边界最大值能被取到
        float width  = max_pt(1) - min_pt(1) + 2 * epsilon;
        float height = max_pt(2) - min_pt(2) + 2 * epsilon;
        Vector3f origin(min_pt(0), min_pt(1), min_pt(2));
        Vector3f map_size(length, width, height);
        origin_x_ = origin.x;
        origin_y_ = origin.y;
        origin_z_ = origin.z;

        Vector3i grid_size;
        grid_size.x = ceil(map_size.x / resolution);
        grid_size.y = ceil(map_size.y / resolution);
        grid_size.z = ceil(map_size.z / resolution);
        int grid_total_size = grid_size.x * grid_size.y * grid_size.z;

        resolution_   = resolution;
        grid_size_x_  = grid_size.x, 
        grid_size_y_  = grid_size.y, 
        grid_size_z_  = grid_size.z, 
        grid_size_yz_ = grid_size.y * grid_size.z;
        occupy_threshold_ = occupy_threshold;
        raycast_step_ = resolution;

        std::vector<int> h_map(grid_total_size, 0);
        // 点云全位于体素边界，有时候会有全空的行，加个很小的偏移
        for (size_t i = 0; i < cloud->points.size(); i++) {
            Vector3f point(cloud->points[i].x + epsilon, cloud->points[i].y + epsilon, cloud->points[i].z + epsilon);
            int idx = Vox2Idx(Pos2Vox(point));
            if (idx < grid_total_size) {
                h_map[idx]++;
            }
        }
        cudaMalloc((void **)&map_cuda_, grid_total_size * sizeof(int));
        cudaMemcpy(map_cuda_, h_map.data(), grid_total_size * sizeof(int), cudaMemcpyHostToDevice);
    }

    __host__ __device__ Vector3i GridMap::Pos2Vox(const Vector3f &pos)
    {
        Vector3i vox;
        vox.x = floor((pos.x - origin_x_) / resolution_);
        vox.y = floor((pos.y - origin_y_) / resolution_);
        vox.z = floor((pos.z - origin_z_) / resolution_);
        return vox;
    }

    __host__ __device__ Vector3f GridMap::Vox2Pos(const Vector3i &vox)
    {
        Vector3f pos;
        pos.x = (vox.x + 0.5f) * resolution_ + origin_x_;
        pos.y = (vox.y + 0.5f) * resolution_ + origin_y_;
        pos.z = (vox.z + 0.5f) * resolution_ + origin_z_;
        return pos;
    }

    __host__ __device__ int GridMap::Vox2Idx(const Vector3i &vox)
    {
        return vox.x * grid_size_yz_ + vox.y * grid_size_z_ + vox.z;
    }

    __host__ __device__ Vector3i GridMap::Idx2Vox(int idx)
    {
        return Vector3i(idx / grid_size_yz_, (idx % grid_size_yz_) / grid_size_z_, idx % grid_size_z_);
    }

    __device__ int GridMap::symmetricIndex(int index, int length)
    {
        index = index % (2 * length - 2);
        if (index < 0)
        {
            index += (2 * length - 2);
        }

        if (index >= length)
        {
            index = 2 * length - 2 - index;
        }
        return index;
    }

    // -1: z越界; 0: 空闲; 1: 占据
    __device__  int GridMap::mapQuery(const Vector3f &pos){
        Vector3i vox = Pos2Vox(pos);
        vox.x = symmetricIndex(vox.x, grid_size_x_);
        vox.y = symmetricIndex(vox.y, grid_size_y_);

        if (vox.z >= grid_size_z_)
            return 0;
        if (vox.z <= 0)
            return 1;

        int idx = Vox2Idx(vox);
        if (map_cuda_[idx] > occupy_threshold_)
            return 1;
        return 0;
    }

    // 同 mapQuery, 但额外查询动态柱子占据栅格 (dyn_map_cuda_)。位置先经过 symmetricIndex 折叠到
    // canonical 网格, 然后单次 O(1) 查表 — 与静态地图查询代价相同。
    __device__ int GridMap::mapQueryWithDyn(const Vector3f &pos)
    {
        Vector3i vox = Pos2Vox(pos);
        vox.x = symmetricIndex(vox.x, grid_size_x_);
        vox.y = symmetricIndex(vox.y, grid_size_y_);

        if (vox.z >= grid_size_z_)
            return 0;
        if (vox.z <= 0)
            return 1;

        int idx = Vox2Idx(vox);
        if (map_cuda_[idx] > occupy_threshold_)
            return 1;
        if (dyn_map_cuda_ != nullptr && dyn_map_cuda_[idx] != 0)
            return 1;
        return 0;
    }

    void GridMap::allocateDynMap()
    {
        dyn_map_total_ = grid_size_x_ * grid_size_y_ * grid_size_z_;
        cudaMalloc((void**)&dyn_map_cuda_, dyn_map_total_ * sizeof(unsigned char));
        cudaMemset(dyn_map_cuda_, 0, dyn_map_total_ * sizeof(unsigned char));
    }

    void GridMap::clearDynMap()
    {
        if (dyn_map_cuda_ != nullptr)
            cudaMemset(dyn_map_cuda_, 0, dyn_map_total_ * sizeof(unsigned char));
    }

    // 每根柱子用 32×32 线程覆盖其 xy 截面 (>= ceil(width_max/resolution) = 15), 32 个 block 覆盖
    // 其 z 高度 (>= ceil(h_max/resolution) = 20); blockIdx.x = obstacle index。
    __global__ void stampDynKernel(unsigned char *dyn_map, GridMap grid_map, const DynObstacle *obs, int n_obs)
    {
        int oi = blockIdx.x;
        if (oi >= n_obs) return;
        DynObstacle o = obs[oi];
        int cx = threadIdx.x;
        int cy = threadIdx.y;
        int cz = blockIdx.y;

        float res = grid_map.getResolution();
        int wcells = (int)ceilf(o.w / res);
        int hcells = (int)ceilf(o.h / res);
        if (cx >= wcells || cy >= wcells || cz >= hcells) return;

        float fx = o.x - 0.5f * o.w + ((float)cx + 0.5f) * res;
        float fy = o.y - 0.5f * o.w + ((float)cy + 0.5f) * res;
        float fz = ((float)cz + 0.5f) * res;

        Vector3i vox = grid_map.Pos2Vox(Vector3f(fx, fy, fz));
        if (vox.x < 0 || vox.x >= grid_map.getGridSizeX() ||
            vox.y < 0 || vox.y >= grid_map.getGridSizeY() ||
            vox.z < 0 || vox.z >= grid_map.getGridSizeZ()) return;
        int idx = grid_map.Vox2Idx(vox);
        dyn_map[idx] = 1;
    }

    void GridMap::stampDynObstacles(const DynObstacle *d_obs, int n_obs)
    {
        if (dyn_map_cuda_ == nullptr || n_obs <= 0) return;
        dim3 block(32, 32, 1);
        dim3 grid(n_obs, 32, 1);
        stampDynKernel<<<grid, block>>>(dyn_map_cuda_, *this, d_obs, n_obs);
    }

    __global__ void cameraRaycastKernel(float* depth_values, unsigned char* mask_values, GridMap grid_map, CameraParams camera_param, cudaMat::SE3<float> T_wc, bool use_dyn)
    {
        int u = threadIdx.x;
        int v = blockIdx.x;

        if (!(u < camera_param.image_width && v < camera_param.image_height))
            return;

        const int W = camera_param.image_width;
        const int H = camera_param.image_height;

        // ---- compute ray direction in camera/body frame ----
        // axis_* = optical axis used for the reported depth: radial for ERP, pinhole z-depth along
        // the (sub-)camera optical axis otherwise.
        float dirx, diry, dirz;
        float axis_x = 1.0f, axis_y = 0.0f, axis_z = 0.0f;
        if (camera_param.panoramic) {
            // ERP: yaw_u = pi - (u+0.5)/W * 2pi;  pitch_v = pi/2 - (v+0.5)/H * vfov
            float yaw   = (float)M_PI - ((float)u + 0.5f) / (float)W * 2.0f * (float)M_PI;
            float vfov  = camera_param.vertical_fov_deg * (float)M_PI / 180.0f;
            float pitch = 0.5f * vfov - ((float)v + 0.5f) / (float)H * vfov;
            float cp = cosf(pitch);
            dirx = cp * cosf(yaw);
            diry = cp * sinf(yaw);
            dirz = sinf(pitch);
        } else if (camera_param.multicam) {
            // Pinhole multi-camera (rectilinear / 小孔成像, NO distortion): each sub-camera is a true
            // perspective pinhole, so straight world lines stay straight (no curvature). fx/fy/cx/cy
            // are the sub-camera intrinsics (90° HFOV -> fx=sub_width/2). Column u -> sub-camera +
            // local column; build the pinhole ray in the sub-camera frame, then rotate by the
            // sub-camera yaw about +z into body frame. Depth is the pinhole z-depth along the
            // sub-camera optical axis.
            int cam = u / camera_param.sub_width;
            if (cam >= camera_param.num_cams) cam = camera_param.num_cams - 1;
            int lu  = u - cam * camera_param.sub_width;
            float y = -((float)lu - camera_param.cx) / camera_param.fx;
            float z = -((float)v  - camera_param.cy) / camera_param.fy;
            float x = 1.0f;
            float length = sqrtf(x * x + y * y + z * z);
            x /= length; y /= length; z /= length;
            float yaw = camera_param.cam_yaw_deg[cam] * (float)M_PI / 180.0f;
            float cyaw = cosf(yaw), syaw = sinf(yaw);
            dirx = cyaw * x - syaw * y;
            diry = syaw * x + cyaw * y;
            dirz = z;
            axis_x = cyaw; axis_y = syaw; axis_z = 0.0f;  // sub-camera optical axis in body frame
        } else {
            // Pinhole: y = -(u-cx)/fx, z = -(v-cy)/fy, x = 1
            float y = -((float)u - camera_param.cx) / camera_param.fx;
            float z = -((float)v - camera_param.cy) / camera_param.fy;
            float x = 1.0f;
            float length = sqrtf(x * x + y * y + z * z);
            dirx = x / length;
            diry = y / length;
            dirz = z / length;
        }

        // ---- raycast with fixed step (radial) ----
        const float step = 0.5f * grid_map.raycast_step_;
        float depth = camera_param.max_depth_dist;
        int scale = 0;
        while (true)
        {
            scale += 1;
            float r = scale * step;
            if (r >= camera_param.max_depth_dist) {
                depth = camera_param.max_depth_dist;
                break;
            }
            float3 point_c = make_float3(dirx * r, diry * r, dirz * r);
            float3 point_w = T_wc * point_c;
            Vector3f point(point_w.x, point_w.y, point_w.z);

            int occupied = use_dyn ? grid_map.mapQueryWithDyn(point) : grid_map.mapQuery(point);
            if (occupied == 1)
            {
                // 栅格化避免平面变曲面
                Vector3i occ_vox_w = grid_map.Pos2Vox(point);
                Vector3f occ_point_w = grid_map.Vox2Pos(occ_vox_w);
                float3 occ_point_w_ = make_float3(occ_point_w.x, occ_point_w.y, occ_point_w.z);
                float3 occ_point_c_ = T_wc.inv() * occ_point_w_;
                if (camera_param.panoramic) {
                    // ERP: radial distance
                    depth = sqrtf(occ_point_c_.x * occ_point_c_.x + occ_point_c_.y * occ_point_c_.y + occ_point_c_.z * occ_point_c_.z);
                } else {
                    // pinhole z-depth along the (sub-)camera optical axis (axis=(1,0,0) for single pinhole)
                    depth = occ_point_c_.x * axis_x + occ_point_c_.y * axis_y + occ_point_c_.z * axis_z;
                }
                break;
            }
        }

        if (camera_param.normalize_depth)
            depth = depth / camera_param.max_depth_dist;
        depth_values[v * W + u] = depth;
        if (mask_values != nullptr)
            mask_values[v * W + u] = 255;  // simulator has no blind region within configured FOV
    }

    void renderDepthImage(GridMap* grid_map, CameraParams* camera_param, cudaMat::SE3<float>& T_wc, cv::Mat& depth_image, cv::Mat* mask_image, bool use_dyn)
    {
        float* depth_values;
        unsigned char* mask_values = nullptr;
        size_t num_elements = camera_param->image_width * camera_param->image_height;
        cudaMallocManaged(&depth_values, num_elements * sizeof(float));
        if (mask_image != nullptr)
            cudaMallocManaged(&mask_values, num_elements * sizeof(unsigned char));

        // 在GPU上启动核函数
        cameraRaycastKernel<<<camera_param->image_height, camera_param->image_width>>>(depth_values, mask_values, *grid_map, *camera_param, T_wc, use_dyn);

        cudaDeviceSynchronize();

        depth_image.create(camera_param->image_height, camera_param->image_width, CV_32FC1);
        cudaMemcpy(depth_image.data, depth_values, num_elements * sizeof(float), cudaMemcpyDeviceToHost);

        if (mask_image != nullptr) {
            mask_image->create(camera_param->image_height, camera_param->image_width, CV_8UC1);
            cudaMemcpy(mask_image->data, mask_values, num_elements * sizeof(unsigned char), cudaMemcpyDeviceToHost);
            cudaFree(mask_values);
        }

        cudaFree(depth_values);
        return;
    }

    __global__ void lidarRaycastKernel(Vector3f* point_values, GridMap grid_map, LidarParams lidar_param, cudaMat::SE3<float> T_wc, bool use_dyn)
    {
        int h = threadIdx.x;
        int v = blockIdx.x;

        // printf("u: %d, v: %d \n", u, v);
        if (h < lidar_param.horizontal_num && v < lidar_param.vertical_lines)
        {   
            float vertical_resolution = (lidar_param.vertical_angle_end - lidar_param.vertical_angle_start) / (lidar_param.vertical_lines - 1);
            float vertical_angle = lidar_param.vertical_angle_start + v * vertical_resolution;
            float sin_vert = std::sin(vertical_angle * M_PI / 180.0);
            float cos_vert = std::cos(vertical_angle * M_PI / 180.0);
            float horizontal_angle = h * lidar_param.horizontal_resolution;
            float sin_horz = std::sin(horizontal_angle * M_PI / 180.0);
            float cos_horz = std::cos(horizontal_angle * M_PI / 180.0);
            // 计算射线方向
            Vector3f ray_direction(cos_vert * cos_horz, cos_vert * sin_horz, sin_vert);

            // 计算每个轴的增量比例
            float dx = ray_direction.x * grid_map.raycast_step_;
            float dy = ray_direction.y * grid_map.raycast_step_;
            float dz = ray_direction.z * grid_map.raycast_step_;

            // 递增射线方向上的每个轴
            int scale = 0;
            Vector3f point_value(0, 0, 0);

            while (1)
            {
                scale += 1;

                float point_x = scale * dx;
                float point_y = scale * dy;
                float point_z = scale * dz;

                float3 point_c = make_float3(point_x, point_y, point_z);
                float3 point_w = T_wc * point_c;

                Vector3f point(point_w.x, point_w.y, point_w.z);

                int occupied = use_dyn ? grid_map.mapQueryWithDyn(point) : grid_map.mapQuery(point);

                float ray_length = sqrtf(point_x * point_x + point_y * point_y + point_z * point_z);

                if (occupied == 1)
                {
                    point_value = Vector3f(point_x, point_y, point_z);
                    Vector3i vox_body = grid_map.Pos2Vox(point_value);  // 栅格化避免平面变曲面
                    point_value = grid_map.Vox2Pos(vox_body);
                    break;
                }

                if (ray_length > lidar_param.max_lidar_dist){
                    break;
                }
            }

            // 将点云值存储到输出数组中，(0, 0, 0)为无效值
            point_values[v * lidar_param.horizontal_num + h] = point_value;
        }
    }

    void renderLidarPointcloud(GridMap *grid_map, LidarParams *lidar_param, cudaMat::SE3<float>& T_wc, pcl::PointCloud<pcl::PointXYZ>& lidar_points, bool use_dyn){
        Vector3f* point_values;
        size_t num_elements = lidar_param->vertical_lines * lidar_param->horizontal_num;
        cudaMallocManaged(&point_values, num_elements * sizeof(Vector3f));

        // 在GPU上启动核函数
        lidarRaycastKernel<<<lidar_param->vertical_lines, lidar_param->horizontal_num>>>(point_values, *grid_map, *lidar_param, T_wc, use_dyn);
        
        cudaDeviceSynchronize();

        std::vector<Vector3f> cpu_points(num_elements);
        cudaMemcpy(cpu_points.data(), point_values, num_elements * sizeof(Vector3f), cudaMemcpyDeviceToHost);
        
        lidar_points.points.clear();
        lidar_points.points.reserve(num_elements);
        
        for (const auto& point : cpu_points) {
            if (point.x != 0 || point.y != 0 || point.z != 0) {
                lidar_points.points.emplace_back(point.x, point.y, point.z);
            }
        }
        cudaFree(point_values);
        return;
    }


    
}