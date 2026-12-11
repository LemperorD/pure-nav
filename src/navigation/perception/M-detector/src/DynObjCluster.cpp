#include <m-detector/DynObjCluster.h>
#include <cluster_predict/EA_disk.h>
#include <algorithm>
#include <chrono>
#include <execution>

namespace {
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point since) {
    return std::chrono::duration<double>(Clock::now() - since).count();
}
}

void DynObjCluster::Init()
{
    xyz_origin << -100., -100., -20.;
    maprange << 200., 200., 40.;
    GridMapedgesize_xy = ceil(maprange(0) / Voxel_revolusion);
    GridMapedgesize_z = ceil(maprange(2) / Voxel_revolusion);
    if (!out_file.empty()) {
        out.open(out_file);
    }
}

void DynObjCluster::Clusterprocess(std::vector<int>& dyn_tag,
                                   const pcl::PointCloud<PointType>& events,
                                   const pcl::PointCloud<PointType>& scan,
                                   const Eigen::Matrix3d& sensor_rotation)
{
    if (events.empty()) {
        return;
    }
    cluster_begin = Clock::now();
    odom_rot = sensor_rotation;
    bbox_t bounds;
    std::unordered_set<int> used_map_set;
    std::vector<std::vector<int>> voxel_clusters;
    VOXEL_CLUSTER cluster;
    cluster.setInputCloud(events);
    cluster.setVoxelResolution(Voxel_revolusion, GridMapedgesize_xy, GridMapedgesize_z, xyz_origin);
    cluster.setExtendRange(cluster_extend_pixel);
    cluster.setMinClusterSize(cluster_min_pixel_number);
    cluster.createVoxelMap(umap, used_map_set);
    cluster.extract(voxel_clusters);
    RefineEvents(dyn_tag, bounds, voxel_clusters, scan, used_map_set);
    umap.clear();
    umap_ground.clear();
    umap_insidebox.clear();
}
void DynObjCluster::RefineEvents(std::vector<int> &dyn_tag, bbox_t &bbox,
                                           std::vector<std::vector<int>> &voxel_clusters, const pcl::PointCloud<PointType> &raw_point, std::unordered_set<int> &used_map_set)
{
    int j = 0;
    pcl::PointCloud<PointType> cluster_points;
    pcl::PointCloud<PointType> true_ground;
    cluster_points.reserve(raw_point.size());
    true_ground.reserve(raw_point.size());
    Eigen::Matrix3f R = odom_rot.cast<float>();
    Eigen::Vector3f world_z = R.col(2);
    int Grid_size_1d = 3;
    int Grid_size = pow(Grid_size_1d, 3);

    const auto t0 = Clock::now();
    for (auto it = voxel_clusters.begin(); it != voxel_clusters.end(); it++, j++)
    {
        Eigen::Vector3f xyz;
        XYZExtract(*(it->begin()), xyz);
        float x_min = xyz(0), x_max = xyz(0);
        float y_min = xyz(1), y_max = xyz(1);
        float z_min = xyz(2), z_max = xyz(2);
        int n = 0;
        for (auto pit = it->begin(); pit != it->end(); ++pit)
        {
            int voxel = *pit;
            umap[voxel].bbox_index = j;
            n = n + umap[voxel].points_num;
            XYZExtract(voxel, xyz);
            if (xyz(0) < x_min)
                x_min = xyz(0);
            if (xyz(1) < y_min)
                y_min = xyz(1);
            if (xyz(2) < z_min)
                z_min = xyz(2);
            if ((xyz(0) + Voxel_revolusion) > x_max)
                x_max = xyz(0) + Voxel_revolusion;
            if ((xyz(1) + Voxel_revolusion) > y_max)
                y_max = xyz(1) + Voxel_revolusion;
            if ((xyz(2) + Voxel_revolusion) > z_max)
                z_max = xyz(2) + Voxel_revolusion;
        }
        float x_size = x_max - x_min;
        float y_size = y_max - y_min;
        float z_size = z_max - z_min;
        if (cluster_min_pixel_number == 1 || (x_size > Voxel_revolusion + 0.001f && y_size > Voxel_revolusion + 0.001f) || (x_size > Voxel_revolusion + 0.001f && z_size > Voxel_revolusion + 0.001f) || (y_size > Voxel_revolusion + 0.001f && z_size > Voxel_revolusion + 0.001f))
        {
            pcl::PointCloud<PointType> clus_pcl;
            bbox.Point_cloud.push_back(clus_pcl);
            std::vector<int> new_point_indices;
            bbox.Point_indices.push_back(new_point_indices);
            bbox.Center.push_back({{x_min, y_min, z_min}, {x_max, y_max, z_max}});
            pcl::PointCloud<PointType> new_pcl;
            bbox.Ground_points.push_back(new_pcl);
            bbox.true_ground.push_back(new_pcl);
            std::unordered_set<int> new_set;
            bbox.Ground_voxels_set.push_back(new_set);
            std::vector<int> new_vec;
            bbox.Ground_voxels_vec.push_back(new_vec);
            bbox.umap_points_num.push_back(n);
        }
        else
        {
            j--;
            for (auto v = it->begin(); v != it->end(); ++v)
            {
                umap[*v].reset();
            }
        }
    }

    const auto t1 = Clock::now();
    double hash_newtime = 0.0;
    std::vector<int> index_bbox(bbox.Center.size());
    for (int i = 0; i < bbox.Center.size(); i++)
    {
        index_bbox[i] = i;
    }
    std::vector<std::unordered_set<int>> used_map_set_vec(bbox.Center.size());
    std::for_each(index_bbox.begin(), index_bbox.end(), [&](const int &bbox_i)
                  {
        PointType center;
        float x_size = (bbox.Center[bbox_i].max.x() - bbox.Center[bbox_i].min.x());
        float y_size = (bbox.Center[bbox_i].max.y() - bbox.Center[bbox_i].min.y());
        float z_size = (bbox.Center[bbox_i].max.z() - bbox.Center[bbox_i].min.z());
        center.x = (.5f * (bbox.Center[bbox_i].min.x() + bbox.Center[bbox_i].max.x()));
        center.y = (.5f * (bbox.Center[bbox_i].min.y() + bbox.Center[bbox_i].max.y()));
        center.z = (.5f * (bbox.Center[bbox_i].min.z() + bbox.Center[bbox_i].max.z()));
        PointType max;
        max.x = bbox.Center[bbox_i].max.x();
        max.y = bbox.Center[bbox_i].max.y();
        max.z = bbox.Center[bbox_i].max.z();
        PointType min;
        min.x = bbox.Center[bbox_i].min.x();
        min.y = bbox.Center[bbox_i].min.y();
        min.z = bbox.Center[bbox_i].min.z();
        int n_x = std::max(1.0f, 1.0f * x_size) / Voxel_revolusion;
        int n_y = std::max(1.0f, 1.0f * y_size) / Voxel_revolusion;
        int n_z = std::max(1.0f, 1.0f * z_size) / Voxel_revolusion;
        const int voxel_center = voxelIndex(center.getVector3fMap(), xyz_origin,
                                            Voxel_revolusion, GridMapedgesize_xy,
                                            GridMapedgesize_z);
        int ii = 0;
        Eigen::Vector3f xyz;
        for (int i = 0; i <= 2 * n_x +1; i++)
        {   
            ii += (i%2 ? 1:-1) * i;
            int jj = 0;
            for (int j = 0; j <= 2 * n_y +1; j++)
            {   
                jj += (j%2 ? 1:-1) * j;
                int kk = 0;
                for (int k = 0; k <= 2 * n_z +1; k++)
                {    
                    kk += (k%2 ? 1:-1) * k;
                    const int voxel = offsetVoxel(voxel_center, ii, jj, kk,
                                                  GridMapedgesize_xy, GridMapedgesize_z);
                    if (voxel < 0) {
                        continue;
                    }
                    XYZExtract(voxel, xyz);
                    Eigen::Vector3f voxel_loc(xyz(0) + 0.5f * Voxel_revolusion, xyz(1) + 0.5f * Voxel_revolusion, xyz(2) + 0.5f * Voxel_revolusion);
                    if ((!umap.count(voxel) || umap.at(voxel).points_num == 0) && !((voxel_loc(0) > min.x && voxel_loc(0) < max.x) && (voxel_loc(1) > min.y && voxel_loc(1) < max.y) && (voxel_loc(2) > min.z && voxel_loc(2) < max.z)))
                    {
                        umap_ground[voxel].bbox_index = bbox_i;
                        used_map_set_vec[bbox_i].insert(voxel);
                        bbox.Ground_voxels_set[bbox_i].emplace(voxel);
                        bbox.Ground_voxels_vec[bbox_i].push_back(voxel);
                    }
                    else if ((!umap.count(voxel) || umap.at(voxel).points_num == 0) && (voxel_loc(0) > min.x && voxel_loc(0) < max.x) && (voxel_loc(1) > min.y && voxel_loc(1) < max.y) && (voxel_loc(2) > min.z && voxel_loc(2) < max.z))
                    {
                        umap_insidebox[voxel].bbox_index = bbox_i;
                        used_map_set_vec[bbox_i].insert(voxel);
                    }
                }
            }
        } });

    for (int bbox_i = 0; bbox_i < bbox.Center.size(); bbox_i++)
    {
        used_map_set.merge(used_map_set_vec[bbox_i]);
    }


    const auto t2 = Clock::now();
    for (int ite = 0; ite < raw_point.size(); ite++)
    {
        if (dyn_tag[ite] == -1)
            continue;
        const int voxel = voxelIndex(raw_point[ite].getVector3fMap(), xyz_origin,
                                     Voxel_revolusion, GridMapedgesize_xy, GridMapedgesize_z);
        if (voxel < 0)
        {
            continue;
        }
        if (umap_ground.count(voxel) && umap_ground.at(voxel).bbox_index > -1)
        {
            bbox.Ground_points[umap_ground[voxel].bbox_index].push_back(raw_point[ite]);
            if (umap_ground[voxel].points_num == 0)
            {
                umap_ground[voxel].cloud.reset(new pcl::PointCloud<PointType>());
                umap_ground[voxel].cloud->reserve(5);
                umap_ground[voxel].cloud_index.reset(new std::vector<int>());
                umap_ground[voxel].cloud_index->reserve(5);
                umap_ground[voxel].cloud->push_back(raw_point[ite]);
                umap_ground[voxel].cloud_index->push_back(ite);
            }
            else
            {
                umap_ground[voxel].cloud->push_back(raw_point[ite]);
                umap_ground[voxel].cloud_index->push_back(ite);
            }
            umap_ground[voxel].points_num++;
            dyn_tag[ite] = 0;
        }
        else if (umap.count(voxel) && umap.at(voxel).points_num > 0 && umap[voxel].bbox_index > -1)
        {
            auto tmp = raw_point[ite];
            tmp.curvature = ite;
            bbox.Point_cloud[umap[voxel].bbox_index].push_back(tmp);
            bbox.Point_indices[umap[voxel].bbox_index].push_back(ite);
            umap[voxel].cloud->push_back(tmp);
            dyn_tag[ite] = 1;
        }
        else if (umap_insidebox.count(voxel) && umap_insidebox.at(voxel).bbox_index > -1)
        {
            auto tmp = raw_point[ite];
            tmp.curvature = ite;
            bbox.Point_cloud[umap_insidebox[voxel].bbox_index].push_back(tmp);
            bbox.Point_indices[umap_insidebox[voxel].bbox_index].push_back(ite);
            if (umap_insidebox[voxel].points_num == 0)
            {
                umap_insidebox[voxel].cloud.reset(new pcl::PointCloud<PointType>());
                umap_insidebox[voxel].cloud->reserve(5);
                umap_insidebox[voxel].cloud->push_back(tmp);
            }
            else
            {
                umap_insidebox[voxel].cloud->push_back(tmp);
            }
            umap_insidebox[voxel].points_num++;
            dyn_tag[ite] = 1;
        }
        else
        {
            dyn_tag[ite] = 0;
        }
    }
    int k = 0;
    const auto t3 = Clock::now();
    std::vector<double> ground_estimate_total_time(index_bbox.size(), 0.0);
    std::vector<double> region_growth_time(index_bbox.size(), 0.0);
    std::for_each(index_bbox.begin(), index_bbox.end(), [&](const int &k)
    {   
        const ClusterBounds& center = bbox.Center[k];
        float x_size = (center.max.x() - center.min.x());
        float y_size = (center.max.y() - center.min.y());
        float z_size = (center.max.z() - center.min.z());
        float x_min = center.min.x();
        float y_min = center.min.y();
        float z_min = center.min.z();
        float x_max = center.max.x();
        float y_max = center.max.y();
        float z_max = center.max.z();

        Eigen::Vector3f ground_norm(0.0, 0.0, 0.0);
        Eigen::Vector4f ground_plane;
        const auto t_ge = Clock::now();
        bool ground_detect = ground_estimate(bbox.Ground_points[k], world_z, ground_norm, ground_plane, bbox.true_ground[k], bbox.Ground_voxels_set[k]);
        ground_estimate_total_time[k] = elapsed(t_ge);
        Eigen::Matrix3f R;
        R.col(0) = ground_norm;
        if(ground_detect)
        {   
            const auto t_rg = Clock::now();
            event_extend(R, ground_detect, bbox, dyn_tag, k);
            region_growth_time[k] = elapsed(t_rg);
            ground_remove(ground_plane, bbox.Point_cloud[k], bbox.Point_indices[k], dyn_tag, bbox.true_ground[k], umap);
        }
        isolate_remove(bbox.Point_cloud[k], bbox.Point_indices[k], dyn_tag);
        if (bbox.Point_cloud[k].empty() || (float)bbox.umap_points_num[k] / (float)bbox.Point_cloud[k].size() < thrustable_thresold) // not trustable
        {   
            for (int i = 0; i < bbox.Point_indices[k].size(); i++)
            {
                dyn_tag[bbox.Point_indices[k][i]] = 0;
            }
        }
        else
        {
            cluster_points += bbox.Point_cloud[k];
            true_ground += bbox.true_ground[k];
        } });
    double total_ground_estimate_total_time=0.0;
    double total_region_growth_time=0.0;
    for(int i = 0; i< index_bbox.size(); i++)
    {
        total_ground_estimate_total_time += ground_estimate_total_time[i];
        total_region_growth_time += region_growth_time[i];
    }
    if(out_file != "") out << total_ground_estimate_total_time << " ";
    if(out_file != "") out << total_region_growth_time << " ";


    const auto t5 = Clock::now();
    double cluster_time = elapsed(cluster_begin) - total_region_growth_time;
    if(out_file != "") out << cluster_time << std::endl;
}

bool DynObjCluster::ground_estimate(const pcl::PointCloud<PointType> &ground_pcl, const Eigen::Vector3f &world_z, Eigen::Vector3f &ground_norm, Eigen::Vector4f &ground_plane, pcl::PointCloud<PointType> &true_ground, std::unordered_set<int> &extend_pixels)
{
    if (!ground_pcl.size() > 0)
        return false;
    int BNUM = std::max(4, (int)ground_pcl.size() / 100);
    const float thershold = 0.10f;
    const float max_angle_from_body = 30.0f / 57.3f;
    pcl::PointCloud<PointType> split_pcl;
    int max_count = 0;
    Eigen::Vector3f max_normvec(0, 0, 0);
    pcl::PointCloud<PointType> max_points;
    for (int i = 0; i < ground_pcl.size(); i++)
    {
        split_pcl.push_back(ground_pcl[i]);
        if (split_pcl.size() == BNUM)
        {
            Eigen::Vector4f plane;
            if (esti_plane(plane, split_pcl) && plane[3] < thershold)
            {
                Eigen::Vector3f normvec = plane.head(3).normalized();
                if (normvec.cross(world_z).norm() < sin(max_angle_from_body))
                {
                    int count = 0;
                    pcl::PointCloud<PointType> tmp_points;
                    for (int j = 0; j < ground_pcl.size(); j++)
                    {
                        Eigen::Vector3f point;
                        point[0] = ground_pcl[j].x;
                        point[1] = ground_pcl[j].y;
                        point[2] = ground_pcl[j].z;
                        float dis = fabs(point.dot(plane.head(3)) + 1.0f) / plane.head(3).norm();
                        if (dis < thershold)
                        {
                            tmp_points.push_back(ground_pcl[j]);
                            count++;
                        }
                    }
                    if (count > max_count)
                    {
                        max_count = count;
                        max_normvec = normvec;
                        ground_plane = plane;
                        max_points = tmp_points;
                        if (max_count > 0.6f * ground_pcl.size())
                            break;
                    }
                }
            }
            split_pcl.clear();
        }
    }
    if (ground_pcl.size() > 0 && (max_count > 0.2f * ground_pcl.size() || max_count > 500))
    {
        Eigen::Vector4f plane;
        if (esti_plane(plane, max_points) && plane[3] < thershold)
        {
            Eigen::Vector3f normvec = plane.head(3).normalized();
            if (normvec.cross(world_z).norm() < sin(max_angle_from_body))
            {
                max_normvec = normvec;
                ground_plane = plane;
            }
        }
        for (int j = 0; j < ground_pcl.size(); j++)
        {
            Eigen::Vector3f point;
            point[0] = ground_pcl[j].x;
            point[1] = ground_pcl[j].y;
            point[2] = ground_pcl[j].z;
            float dis = fabs(point.dot(ground_plane.head(3)) + 1.0f) / ground_plane.head(3).norm();
            if (dis < thershold)
            {
                true_ground.push_back(ground_pcl[j]);
                int voxel = floor((ground_pcl[j].x - xyz_origin(0)) / Voxel_revolusion) * GridMapedgesize_xy * GridMapedgesize_z + floor((ground_pcl[j].y - xyz_origin(1)) / Voxel_revolusion) * GridMapedgesize_z + floor((ground_pcl[j].z - xyz_origin(2)) / Voxel_revolusion);
                extend_pixels.erase(voxel);
            }
        }
        if (max_normvec[2] < 0)
            max_normvec *= -1;
        ground_norm = max_normvec;
    }
    if (abs(ground_norm.norm() - 1.0f) < 0.1f)
        return true;
    else
        return false;
}

void DynObjCluster::ground_remove(const Eigen::Vector4f &ground_plane, pcl::PointCloud<PointType> &cluster_pcl, std::vector<int> &cluster_pcl_ind, std::vector<int> &dyn_tag, pcl::PointCloud<PointType> &true_ground, VoxelCells &umap)
{
    const float thershold = 0.10f;
    pcl::PointCloud<PointType> new_clustet_pcl;
    std::vector<int> new_cluster_pcl_ind;
    for (int i = 0; i < cluster_pcl.size(); i++)
    {
        Eigen::Vector3f point;
        point[0] = cluster_pcl[i].x;
        point[1] = cluster_pcl[i].y;
        point[2] = cluster_pcl[i].z;
        float dis = fabs(point.dot(ground_plane.head(3)) + 1.0f) / ground_plane.head(3).norm();
        if (dis > thershold)
        {
            new_clustet_pcl.push_back(cluster_pcl[i]);
            new_cluster_pcl_ind.push_back(cluster_pcl_ind[i]);
        }
        else
        {
            dyn_tag[cluster_pcl_ind[i]] = 0;
            true_ground.push_back(cluster_pcl[i]);
        }
    }
    cluster_pcl = new_clustet_pcl;
    cluster_pcl_ind = new_cluster_pcl_ind;
}

void DynObjCluster::isolate_remove(pcl::PointCloud<PointType> &cluster_pcl, std::vector<int> &cluster_pcl_ind, std::vector<int> &dyn_tag)
{
    if (cluster_pcl.size() < 2)
    {
        return;
    }
    pcl::PointCloud<PointType> new_cluster_pcl;
    std::vector<int> new_cluster_pcl_ind;
    VOXEL_CLUSTER cluster;
    std::unordered_map<int, Point_Cloud::Ptr> umap_cluster;
    std::vector<std::vector<int>> voxel_cluster;
    cluster.setInputCloud(cluster_pcl);
    cluster.setVoxelResolution(Voxel_revolusion, GridMapedgesize_xy, GridMapedgesize_z, xyz_origin);
    cluster.setExtendRange(cluster_extend_pixel);
    cluster.setMinClusterSize(cluster_min_pixel_number);
    cluster.createVoxelMap(umap_cluster);
    cluster.extract(voxel_cluster);
    int max_cluster_ind = 0;
    int max_voxel_num = 0;
    for (int i = 0; i < voxel_cluster.size(); i++)
    {
        if (voxel_cluster[i].size() > max_voxel_num)
        {
            max_cluster_ind = i;
            max_voxel_num = voxel_cluster[i].size();
        }
    }
    std::unordered_set<int> dyn_index;
    for (int i = 0; i < max_voxel_num; i++)
    {
        int voxel = voxel_cluster[max_cluster_ind][i];
        for (int j = 0; j < umap_cluster[voxel]->cloud->size(); j++)
        {
            new_cluster_pcl.push_back(umap_cluster[voxel]->cloud->points[j]);
            new_cluster_pcl_ind.push_back(cluster_pcl_ind[umap_cluster[voxel]->cloud_index->at(j)]);
            dyn_index.insert(cluster_pcl_ind[umap_cluster[voxel]->cloud_index->at(j)]);
        }
    }
    for (int i = 0; i < cluster_pcl_ind.size(); i++)
    {
        if (!dyn_index.count(cluster_pcl_ind[i]))
        {
            dyn_tag[cluster_pcl_ind[i]] = 0;
        }
    }
    std::unordered_map<int, Point_Cloud::Ptr>().swap(umap_cluster);
    cluster_pcl = new_cluster_pcl;
    cluster_pcl_ind = new_cluster_pcl_ind;
}

void DynObjCluster::oobb_estimate(const VoxelMap &vmap, const pcl::PointCloud<PointType> &points, Eigen::Vector3f &min_point_obj,
                                  Eigen::Vector3f &max_point_obj, Eigen::Matrix3f &R, const Eigen::Vector3f ground_norm)
{
    int NMATCH = 5;
    int n = 3; // number of rings
    EA_disk disk(n);
    std::vector<std::vector<Eigen::Vector4f>> NormVectorMap(disk.size);
    std::vector<std::vector<int>> PointSizeList(disk.size);
    for (int i = 0; i < vmap.size(); i++)
    {
        if (!vmap[i].empty() && vmap[i].points.size() >= NMATCH)
        {
            Eigen::Vector4f plane;

            if (esti_plane(plane, vmap[i]))
            {
                plane.head(3) = plane.head(3).normalized();
                if (plane[2] < 0)
                {
                    plane.head(3) *= -1;
                }
                Eigen::Vector2f sphere_coor;
                disk.CatesianToSphere(plane.head(3), sphere_coor);
                Eigen::Vector2f disk_coor;
                disk.SphereToDisk(sphere_coor, disk_coor);
                int index = disk.index_find(disk_coor);
                if (index > pow(2 * (n - 1) + 1, 2) + 4 * n)
                {
                    index = index - 4 * n;
                    plane.head(3) *= -1;
                }
                NormVectorMap[index].push_back(plane);
                PointSizeList[index].push_back(vmap[i].size());
            }
        }
    }
    int max_ind = 0, sec_ind = 0;
    float max_award = 0.0, sec_award = 0.0;
    for (int i = 0; i < NormVectorMap.size(); i++)
    {
        if (!NormVectorMap[i].empty())
        {
            float award = 0.0;
            for (int ite = 0; ite < NormVectorMap[i].size(); ite++)
            {
                award += std::sqrt(PointSizeList[i][ite]) / NormVectorMap[i][ite](3);
            }
            if (award > max_award)
            {
                sec_award = max_award;
                sec_ind = max_ind;
                max_award = award;
                max_ind = i;
            }
            else if (award > sec_award)
            {
                sec_award = award;
                sec_ind = i;
            }
        }
    }
    Eigen::Vector3f direction_main(0.0f, 0.0f, 0.0f);
    Eigen::Vector3f direction_aux(0.0f, 0.0f, 0.0f);
    if (max_award > 0)
    {
        for (int ite = 0; ite < NormVectorMap[max_ind].size(); ite++)
        {
            direction_main = direction_main + NormVectorMap[max_ind][ite].head(3) * PointSizeList[max_ind][ite] / NormVectorMap[max_ind][ite](3);
        }
        direction_main.normalize();
    }
    else
        direction_main << 0.0, 0.0, 1.0;
    if (sec_award > 0)
    {
        for (int ite = 0; ite < NormVectorMap[sec_ind].size(); ite++)
        {
            direction_aux = direction_aux + NormVectorMap[sec_ind][ite].head(3) * PointSizeList[sec_ind][ite] / NormVectorMap[sec_ind][ite](3);
        }
        direction_aux.normalize();
    }
    else
        direction_aux << 1.0, 0.0, 0.0;

    if (ground_norm.norm() < 0.1)
    {
        R.col(0) = direction_main;
        R.col(1) = (direction_aux - direction_aux.dot(R.col(0)) * R.col(0)).normalized();
        Eigen::Vector3f world_z(0.0, 0.0, 1.0);
        if (abs(R.col(1).dot(world_z)) > 0.866f)
        {
            R.col(2) = R.col(1);
            R.col(1) = -(R.col(0).cross(R.col(2))).normalized();
        }
        else if (abs(R.col(0).dot(world_z)) > 0.866f)
        {
            R.col(1).swap(R.col(0));
            R.col(2) = R.col(1);
            R.col(1) = -(R.col(0).cross(R.col(2))).normalized();
        }
        else
        {
            R.col(2) = (R.col(0).cross(R.col(1))).normalized();
        }
    }
    else
    {
        R.col(0) = ground_norm;
        if (ground_norm.dot(direction_main) > 0.95)
        {
            direction_main = direction_aux;
        }
        R.col(1) = (direction_main - direction_main.dot(R.col(0)) * R.col(0)).normalized();
        R.col(2) = (R.col(0).cross(R.col(1))).normalized();
    }

    Eigen::Vector3f point_vec(points[0].x, points[0].y, points[0].z);
    Eigen::Vector3f project = (point_vec.transpose() * R).transpose();
    float x_min = project[0], x_max = project[0];
    float y_min = project[1], y_max = project[1];
    float z_min = project[2], z_max = project[2];
    for (int pit = 0; pit < points.size(); pit++)
    {
        point_vec << points[pit].x, points[pit].y, points[pit].z;
        project = (point_vec.transpose() * R).transpose();
        if (project[0] < x_min)
            x_min = project[0];
        if (project[1] < y_min)
            y_min = project[1];
        if (project[2] < z_min)
            z_min = project[2];
        if (project[0] > x_max)
            x_max = project[0];
        if (project[1] > y_max)
            y_max = project[1];
        if (project[2] > z_max)
            z_max = project[2];
    }
    max_point_obj << x_max, y_max, z_max;
    min_point_obj << x_min, y_min, z_min;
}

void DynObjCluster::event_extend(const Eigen::Matrix3f &R, bool ground_detect,
                                 bbox_t &bbox, std::vector<int> &dyn_tag, const int &bbox_index)
{
    for (int i = 0; i < bbox.Ground_voxels_vec[bbox_index].size(); i++)
    {
        int voxel_cur = bbox.Ground_voxels_vec[bbox_index][i];
        if (bbox.Ground_voxels_set[bbox_index].count(voxel_cur) && umap_ground[voxel_cur].points_num > 2)
        {
            int x_ind[6] = {1, -1, 0, 0, 0, 0};
            int y_ind[6] = {0, 0, 1, -1, 0, 0};
            int z_ind[6] = {0, 0, 0, 0, 1, -1};
            for (int ind = 0; ind < 6; ind++)
            {
                const int voxel_neighbor = offsetVoxel(voxel_cur, x_ind[ind], y_ind[ind], z_ind[ind],
                                                       GridMapedgesize_xy, GridMapedgesize_z);
                if (voxel_neighbor < 0)
                    continue;
                if ((umap_insidebox.count(voxel_neighbor) && umap_insidebox.at(voxel_neighbor).bbox_index > -1 && umap_insidebox[voxel_neighbor].points_num > 0 && umap_insidebox[voxel_neighbor].bbox_index == bbox_index) || (umap.count(voxel_neighbor) && umap.at(voxel_neighbor).points_num > 0 && umap[voxel_neighbor].cloud->size() > 0 && umap[voxel_neighbor].bbox_index == bbox_index))
                {
                    pcl::PointCloud<PointType> points = *(umap_ground[voxel_cur].cloud);
                    Eigen::Vector4f plane;
                    if (ground_detect)
                    {
                        if (esti_plane(plane, points) && abs(R.col(0).dot(plane.head(3).normalized())) < 0.8f)
                        {
                            umap[voxel_cur].bbox_index = bbox_index;
                            umap[voxel_cur].cloud = umap_ground[voxel_cur].cloud;
                            bbox.Point_cloud[bbox_index] += points;
                            for (int j = 0; j < umap_ground[voxel_cur].cloud_index->size(); j++)
                            {
                                dyn_tag[umap_ground[voxel_cur].cloud_index->at(j)] = 1;
                                bbox.Point_indices[bbox_index].push_back(umap_ground[voxel_cur].cloud_index->at(j));
                            }
                            break;
                        }
                    }
                }
            }
        }
    }
}

bool DynObjCluster::esti_plane(Eigen::Vector4f &pca_result, const pcl::PointCloud<PointType> &point)
{
    const float threshold = 0.1;
    int point_size = point.size();
    Eigen::Matrix<float, Eigen::Dynamic, 3> A;
    Eigen::Matrix<float, Eigen::Dynamic, 1> b;
    A.resize(point_size, 3);
    b.resize(point_size, 1);
    b.setOnes();
    b *= -1.0f;
    for (int j = 0; j < point_size; j++)
    {
        A(j, 0) = point[j].x;
        A(j, 1) = point[j].y;
        A(j, 2) = point[j].z;
    }
    Eigen::Vector3f normvec = A.colPivHouseholderQr().solve(b);
    float norm = normvec.norm();
    float average_dis = 0.0;
    for (int j = 0; j < point_size; j++)
    {
        float tmp = fabs(normvec.dot(A.row(j)) + 1.0);
        average_dis += tmp;
        if (tmp > threshold)
        {
            return false;
        }
    }
    average_dis = std::max(0.01f, average_dis / point_size / norm);
    pca_result(0) = normvec(0);
    pca_result(1) = normvec(1);
    pca_result(2) = normvec(2);
    pca_result(3) = average_dis;
    return true;
}

void DynObjCluster::XYZExtract(const int &position, Eigen::Vector3f &xyz)
{
    const int xy = position / GridMapedgesize_z;
    xyz = xyz_origin + Voxel_revolusion * Eigen::Vector3f(
        xy / GridMapedgesize_xy, xy % GridMapedgesize_xy, position % GridMapedgesize_z);
}
