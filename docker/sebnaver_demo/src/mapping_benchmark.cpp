// Wall-clock time of the upstream mapping step (TerrainAnalyzer::cloudCallback: point cloud to
// GPU, elevation, inpainting, SE(2) traversability, copy to CPU, signed distance field) for one
// grid size, set by the /terrain_analyzer/elevation_map parameters. The clouds are the ones that
// the upstream lidar simulator publishes; each one is processed once.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <terrain_analyzer/TerrainAnalyzer.hpp>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "mapping_benchmark");
    ros::NodeHandle nh("~");
    int frames = 100;
    int warmup = 10;
    nh.getParam("frames", frames);
    nh.getParam("warmup", warmup);

    terrain_analyzer::TerrainAnalyzer analyzer;
    if (!analyzer.init(nh))
        return 1;

    sensor_msgs::PointCloud2ConstPtr cloud;
    ros::NodeHandle input;
    ros::Subscriber sub = input.subscribe<sensor_msgs::PointCloud2>(
        "bench_cloud", 1,
        boost::function<void(const sensor_msgs::PointCloud2ConstPtr &)>(
            [&cloud](const sensor_msgs::PointCloud2ConstPtr &msg) { cloud = msg; }));

    std::vector<double> times;
    double points = 0.0;
    int seen = 0;
    const ros::WallTime begin = ros::WallTime::now();
    while (ros::ok() && static_cast<int>(times.size()) < frames)
    {
        if ((ros::WallTime::now() - begin).toSec() > 90.0)
        {
            std::fprintf(stderr, "no clouds\n");
            return 1;
        }
        ros::getGlobalCallbackQueue()->callAvailable(ros::WallDuration(0.02));
        if (!cloud)
            continue;
        const auto t0 = std::chrono::steady_clock::now();
        analyzer.cloudCallback(cloud);
        const auto t1 = std::chrono::steady_clock::now();
        if (seen++ >= warmup)
        {
            times.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
            points += cloud->width * cloud->height;
        }
        cloud.reset();
    }
    if (times.empty())
        return 1;
    double sum = 0.0;
    double worst = 0.0;
    for (const double t : times)
    {
        sum += t;
        worst = std::max(worst, t);
    }
    std::printf("MAPPING mean_ms=%.3f max_ms=%.3f frames=%zu points=%.0f\n", sum / times.size(),
                worst, times.size(), points / times.size());
    std::fflush(stdout);
    // The destructor of TerrainAnalyzer aborts (boost::lock_error, also seen when the upstream node
    // is stopped): leave without running it.
    std::_Exit(0);
}
