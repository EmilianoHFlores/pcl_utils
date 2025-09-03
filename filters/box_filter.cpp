#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <iostream>
#include <string>

int main(int argc, char** argv)
{
    if (argc != 9) {
        std::cerr << "Usage: " << argv[0] << " input.pcd output.pcd xmin xmax ymin ymax zmin zmax\n";
        return 1;
    }

    std::string input_file = argv[1];
    std::string output_file = argv[2];
    float xmin = std::stof(argv[3]);
    float xmax = std::stof(argv[4]);
    float ymin = std::stof(argv[5]);
    float ymax = std::stof(argv[6]);
    float zmin = std::stof(argv[7]);
    float zmax = std::stof(argv[8]);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);

    if (pcl::io::loadPCDFile<pcl::PointXYZ>(input_file, *cloud) == -1) {
        std::cerr << "Couldn't read file " << input_file << std::endl;
        return 1;
    }

    // Filter X
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("x");
    pass.setFilterLimits(xmin, xmax);
    pass.filter(*cloud_filtered);

    // Filter Y
    pass.setInputCloud(cloud_filtered);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(ymin, ymax);
    pass.filter(*cloud_filtered);

    // Filter Z
    pass.setInputCloud(cloud_filtered);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(zmin, zmax);
    pass.filter(*cloud_filtered);

    pcl::io::savePCDFileBinary(output_file, *cloud_filtered);

    std::cout << "Filtered cloud saved to " << output_file << " with " << cloud_filtered->size() << " points.\n";
    return 0;
}