#include <iostream>
#include <vector>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>


// This program loads a PCD file, performs Euclidean clustering to identify clusters
// Usage: cluster_cleaner <input_pcd_file> <output_pcd_file> <cluster_tolerance>
// Cluster tolerance is optional, defaults to 0.1m
// Min cluster size is also optional, defaults to 25
int main(int argc, char** argv)
{
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <input_pcd_file> <output_pcd_file> <cluster_tolerance> <min_cluster_size>" << std::endl;
        return -1;
    }
    std::string input_pcd = argv[1];
    std::string output_pcd = argv[2];
    // Minimum number of points for a cluster to be extracted
    const int min_cluster_size = 10;
    // below this will be eliminated
    const int min_cluster_clean = argc > 4 ? std::stoi(argv[4]) : 25;

    // Load point cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(input_pcd, *cloud) == -1) {
        std::cerr << "Couldn't read file " << input_pcd << std::endl;
        return -1;
    }
    std::cout << "Loaded " << cloud->points.size() << " data points from " << input_pcd << std::endl;

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(argc > 2 ? std::stof(argv[3]) : 0.1);
    ec.setMinClusterSize(min_cluster_size);
    ec.setMaxClusterSize(250000);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);
    ec.extract(cluster_indices);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cleaned_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (const auto& indices : cluster_indices) {
        if (indices.indices.size() >= min_cluster_clean) {
            for (int idx : indices.indices) {
                cleaned_cloud->points.push_back(cloud->points[idx]);
            }
        }
    }
    cleaned_cloud->width = cleaned_cloud->points.size();
    cleaned_cloud->height = 1;
    cleaned_cloud->is_dense = true;

    std::cout << "Kept " << cleaned_cloud->points.size() << " points after cleaning." << std::endl;
    pcl::io::savePCDFileASCII(output_pcd, *cleaned_cloud);
    std::cout << "Saved " << cleaned_cloud->points.size() << " points to " << output_pcd << std::endl;

    return 0;
}