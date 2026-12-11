#ifndef VOXEL_CLUSTER_H
#define VOXEL_CLUSTER_H

#include <Eigen/Core>
#include <unordered_map>
#include <unordered_set>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#define HASH_length     10000
class VOXEL {
public:
    int64_t x, y, z;

    VOXEL(int64_t vx = 0, int64_t vy = 0, int64_t vz = 0)
        : x(vx), y(vy), z(vz) {}

    bool operator==(const VOXEL &other) const {
        return (this->x == other.x && this->y == other.y && this->z == other.z);
    }
};
typedef pcl::PointXYZINormal PointType;

struct Point_Cloud {
    typedef std::shared_ptr<Point_Cloud> Ptr;
    int bbox_index{-1};
    int points_num{0};
    pcl::PointCloud<PointType>::Ptr cloud;
    std::shared_ptr<std::vector<int>> cloud_index;
    Point_Cloud(PointType point, int index)
    {
        this->cloud->points.push_back(point);
        this->bbox_index = index;
    }

    Point_Cloud(int index)
    {
        this->bbox_index = index;
    }
    
    Point_Cloud(){
    }

    Point_Cloud(PointType point)
    {   
        this->cloud.reset(new pcl::PointCloud<PointType>());
        this->cloud->reserve(5);
        this->cloud->points.push_back(point);
    }

    ~Point_Cloud(){};

    void reset()
    {   
        this->points_num = 0;
        this->bbox_index = -1;
    }
};

using VoxelCells = std::unordered_map<int, Point_Cloud>;

// Keep axis bounds separate before flattening. Using a floating-point flat
// index loses low-order z bits at MID360's 200 x 200 x 40 m grid extent.
inline int voxelIndex(const Eigen::Vector3f& point, const Eigen::Vector3f& origin,
                      double resolution, int xy_size, int z_size)
{
    const Eigen::Array3d cell =
        ((point.cast<double>() - origin.cast<double>()) / resolution).array().floor();
    if (!(cell >= 0.).all() || cell.x() >= xy_size || cell.y() >= xy_size
        || cell.z() >= z_size) {
        return -1;
    }
    const Eigen::Vector3i xyz = cell.cast<int>();
    return (xyz.x() * xy_size + xyz.y()) * z_size + xyz.z();
}

inline int offsetVoxel(int id, int dx, int dy, int dz, int xy_size, int z_size)
{
    const int x = (id / z_size) / xy_size + dx;
    const int y = (id / z_size) % xy_size + dy;
    const int z = id % z_size + dz;
    if (x < 0 || x >= xy_size || y < 0 || y >= xy_size || z < 0 || z >= z_size) {
        return -1;
    }
    return (x * xy_size + y) * z_size + z;
}


struct test_struct{
    int bbox_index{-1};
    int points_num{0};
    pcl::PointCloud<PointType>::Ptr cloud;
    std::vector<int>* cloud_index;

    
    test_struct(int index)
    {
        bbox_index = index;
    }
    
    test_struct(){
        bbox_index = -1;
        points_num = 0;
    }

    ~test_struct(){};

    void reset()
    {   
        // int i = 0;
        // if(this->cloud->size()>0) this->cloud->clear();
        // this->bbox_index = -1;
        this->points_num = 0;
        this->bbox_index = -1;
        // points_num = 0;
        // this->cloud_index.clear();
    };

};
// Hash value
namespace std {
template <> struct hash<VOXEL> {
  int64_t operator()(const VOXEL &s) const {
    using std::hash;
    using std::size_t;
    return (s.z * HASH_length * HASH_length + s.y * HASH_length + s.x);
  }
};
}

class VOXEL_CLUSTER
{
public:
    typedef pcl::PointXYZINormal PointType;
    std::vector<int> voxel_list;
    std::unordered_set<int> voxel_set;

    VOXEL_CLUSTER(){};
    ~VOXEL_CLUSTER(){};
    void setInputCloud(const pcl::PointCloud<PointType> &points_in)
    {
        points_ = points_in;
    }
    
    void setVoxelResolution(float voxel_length, int edge_size_xy, int edge_size_z, const Eigen::Vector3f &xyz_origin_in)
    {
        Voxel_revolusion = voxel_length;
        Grid_edge_size_xy = edge_size_xy;
        Grid_edge_size_z = edge_size_z;
        xyz_origin = xyz_origin_in;
    }

    void setExtendRange(int range)
    {
        max_range = range;
    }

    void setMinClusterSize(int min_cluster_voxels)
    {
        min_cluster_voxels_ = min_cluster_voxels;
    }

    void createVoxelMap(VoxelCells& umap_in, std::unordered_set<int> &used_map_set)
    {   
        for (int i = 0; i < points_.size(); i++)
        {
            PointType tmp;
            tmp.x = points_.points[i].x;
            tmp.y = points_.points[i].y;
            tmp.z = points_.points[i].z;
            tmp.intensity = 0;
            // VOXEL voxel(floor(tmp.x/Voxel_revolusion), floor(tmp.y/Voxel_revolusion), floor(tmp.z/Voxel_revolusion));
            const int position = voxelIndex(tmp.getVector3fMap(), xyz_origin,
                                            Voxel_revolusion, Grid_edge_size_xy,
                                            Grid_edge_size_z);
            if (position < 0) {
                continue;
            }
            if (umap_in[position].points_num > 0)
            {
                // umap[voxel].cloud.push_back(tmp);
                umap_in[position].points_num = umap_in[position].points_num + 1;
                continue;
            }
            else
            {   
                used_map_set.insert(position);
                voxel_list.push_back(position);
                voxel_set.insert(position);
                // umap_in[voxel] = new Point_Cloud(-1);
                umap_in[position].cloud.reset(new pcl::PointCloud<PointType>());
                umap_in[position].cloud_index.reset(new std::vector<int>());
                umap_in[position].points_num = 1;
            }    
        }
    }

    void createVoxelMap(VoxelCells& umap_in, bool index_en)
    {   
        for (int i = 0; i < points_.size(); i++)
        {
            PointType tmp;
            tmp.x = points_.points[i].x;
            tmp.y = points_.points[i].y;
            tmp.z = points_.points[i].z;
            tmp.intensity = 0;
            const int position = voxelIndex(tmp.getVector3fMap(), xyz_origin,
                                            Voxel_revolusion, Grid_edge_size_xy,
                                            Grid_edge_size_z);
            if (position < 0) {
                continue;
            }
            if (umap_in[position].points_num > 0)
            {   
                umap_in[position].cloud->push_back(tmp);
                umap_in[position].points_num = umap_in[position].points_num + 1;
                umap_in[position].cloud_index->push_back(i);
                continue;
            }
            else
            {   
                voxel_list.push_back(position);
                voxel_set.insert(position);
                // Point_Cloud new_ptr(tmp);
                // umap_in[position] = new_ptr;
                umap_in[position].cloud.reset(new pcl::PointCloud<PointType>());
                umap_in[position].cloud->reserve(5);
                umap_in[position].cloud->push_back(tmp);
                // umap_in[voxel] = new Point_Cloud(tmp);
                umap_in[position].points_num = 1;
                umap_in[position].cloud_index.reset(new std::vector<int>());
                umap_in[position].cloud_index->reserve(5);
                umap_in[position].cloud_index->push_back(i);
            }    
        }
    }

    void createVoxelMap(std::unordered_map<int, Point_Cloud::Ptr> &umap)
    {
        for (int i = 0; i < points_.size(); i++)
        {
            PointType tmp;
            tmp.x = points_.points[i].x;
            tmp.y = points_.points[i].y;
            tmp.z = points_.points[i].z;
            const int position = voxelIndex(tmp.getVector3fMap(), xyz_origin,
                                            Voxel_revolusion, Grid_edge_size_xy,
                                            Grid_edge_size_z);
            if (position < 0) {
                continue;
            }
            if (umap.count(position))
            {   
                umap[position]->cloud->push_back(tmp);
                umap[position]->points_num = umap[position]->points_num + 1;
                umap[position]->cloud_index->push_back(i);
                continue;
            }
            else
            {   
                voxel_list.push_back(position);
                voxel_set.insert(position);
                umap[position].reset(new Point_Cloud(tmp));
                // umap_in[voxel] = new Point_Cloud(tmp);
                umap[position]->points_num = 1;
                umap[position]->cloud_index.reset(new std::vector<int>());
                umap[position]->cloud_index->reserve(5);
                umap[position]->cloud_index->push_back(i);
            }    
        }
    }

    void extendVoxelNeighbor(int voxel, std::unordered_set<int>& voxel_added)
    {
        std::vector<int> pending{voxel};
        const int max_squared = max_range * max_range;
        while (!pending.empty()) {
            const int current = pending.back();
            pending.pop_back();
            for (int x = -max_range; x <= max_range; ++x) {
                for (int y = -max_range; y <= max_range; ++y) {
                    for (int z = -max_range; z <= max_range; ++z) {
                        if (x*x + y*y + z*z > max_squared) {
                            continue;
                        }
                        const int next = offsetVoxel(current, x, y, z,
                            Grid_edge_size_xy, Grid_edge_size_z);
                        if (voxel_set.count(next) && voxel_added.insert(next).second) {
                            pending.push_back(next);
                        }
                    }
                }
            }
        }
    }

    void extract(std::vector<std::vector<int>> &voxel_clusters)
    {   
        // std::vector<Point_Cloud> umap_copy = umap;
        // std::unordered_set<int> voxel_set_copy = voxel_set;
        for (int voxel_ind = 0; voxel_ind < voxel_list.size(); voxel_ind++)
        {   
            int voxel_cur = voxel_list[voxel_ind];
            if (voxel_set.count(voxel_cur))
            {
                std::unordered_set<int> voxel_added;
                voxel_added.emplace(voxel_cur);
                extendVoxelNeighbor(voxel_cur, voxel_added);
                int size = 0;
                std::vector<int> voxel_candidate_vec;
                for(auto iter=voxel_added.begin(); iter!=voxel_added.end(); ++iter)
                {
                    voxel_set.erase(*iter);
                    // std::cout << "erase: " << *iter << std::endl;
                    voxel_candidate_vec.push_back(*iter);
                    size++;
                }
                if (size >= min_cluster_voxels_)
                {
                    // std::cout << "---------------";
                    voxel_clusters.push_back(voxel_candidate_vec);
                    // for(auto iter=voxel_added.begin(); iter!=voxel_added.end(); ++iter)
                    // {
                    //     voxel_set.erase(*iter);
                    // }   
                }
            }
            else
            {
                continue;
            } 
        }
        // std::vector<Point_Cloud>().swap(umap_copy);
        // std::vector<Point_Cloud>().swap(umap);
    }

protected:
    pcl::PointCloud<PointType> points_;
    float Voxel_revolusion;
    int Grid_edge_size_xy;
    int Grid_edge_size_z;
    Eigen::Vector3f xyz_origin;
    std::vector<Point_Cloud> umap;
    int max_range;
    // int x_neighbor[6] = {1, -1, 0, 0,  0,  0};
    // int y_neighbor[6] = {0, 0, 1, -1,  0,  0};
    // int z_neighbor[6] = {0, 0, 0,  0, -1, -1};
    int min_cluster_voxels_;
};

#endif