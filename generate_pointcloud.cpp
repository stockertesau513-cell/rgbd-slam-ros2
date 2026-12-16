#include <opencv2/opencv.hpp>

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <limits>
#include <iomanip>
#include <cstdint>

using namespace std;

// 彩色三维点
struct PointXYZRGB
{
    double x;
    double y;
    double z;

    int r;
    int g;
    int b;
};

int main()
{
    const string dataset =
        "data/rgbd_dataset_freiburg1_xyz/";

    // 1. 相机内参
    const double fx = 525.0;
    const double fy = 525.0;
    const double cx = 319.5;
    const double cy = 239.5;

    const double depthFactor = 5000.0;

    // 2. 读取第一组关联结果
    ifstream associations("results/associations.txt");

    double rgbTimestamp;
    double depthTimestamp;

    string rgbPath;
    string depthPath;

    if (!(associations >> rgbTimestamp
                       >> rgbPath
                       >> depthTimestamp
                       >> depthPath))
    {
        cerr << "Cannot read associations!" << endl;
        return 1;
    }

    cout << "RGB: " << rgbPath << endl;
    cout << "Depth: " << depthPath << endl;

    // 3. 读取RGB图像和原始深度图
    cv::Mat rgb = cv::imread(
        dataset + rgbPath,
        cv::IMREAD_COLOR
    );

    cv::Mat depth = cv::imread(
        dataset + depthPath,
        cv::IMREAD_UNCHANGED
    );

    if (rgb.empty() || depth.empty())
    {
        cerr << "Cannot read images!" << endl;
        return 1;
    }

    if (depth.type() != CV_16UC1)
    {
        cerr << "Incorrect depth image type!" << endl;
        return 1;
    }

    if (rgb.size() != depth.size())
    {
        cerr << "Image size mismatch!" << endl;
        return 1;
    }

    if (rgb.cols != 640 || rgb.rows != 480)
    {
        cerr << "Unexpected image resolution!" << endl;
        return 1;
    }

    cout << "Image size: "
         << rgb.cols << " x " << rgb.rows << endl;

    cout << "RGB channels: "
         << rgb.channels() << endl;

    cout << "Depth channels: "
         << depth.channels() << endl;

    cout << "Depth type: CV_16UC1" << endl;

    // 4. 创建点云容器
    vector<PointXYZRGB> cloud;

    cloud.reserve(depth.total());

    double minDepth =
        numeric_limits<double>::max();

    double maxDepth = 0.0;
    double sumDepth = 0.0;

    size_t invalidCount = 0;

    // 5. 遍历每个像素
    for (int v = 0; v < depth.rows; v++)
    {
        for (int u = 0; u < depth.cols; u++)
        {
            uint16_t d =
                depth.at<uint16_t>(v, u);

            // 跳过无效深度
            if (d == 0)
            {
                invalidCount++;
                continue;
            }

            // 深度转换为米
            double z = d / depthFactor;

            // 二维像素反投影到三维空间
            double x = (u - cx) * z / fx;
            double y = (v - cy) * z / fy;

            // OpenCV默认采用BGR顺序
            cv::Vec3b color =
                rgb.at<cv::Vec3b>(v, u);

            cloud.push_back({
                x,
                y,
                z,
                color[2],
                color[1],
                color[0]
            });

            minDepth = std::min(minDepth, z);
            maxDepth = std::max(maxDepth, z);
            sumDepth += z;
        }
    }

    if (cloud.empty())
    {
        cerr << "No valid points!" << endl;
        return 1;
    }

    // 6. 保存PLY彩色点云
    ofstream ply("results/pointcloud.ply");

    if (!ply.is_open())
    {
        cerr << "Cannot create PLY file!" << endl;
        return 1;
    }

    ply << "ply\n";
    ply << "format ascii 1.0\n";

    ply << "element vertex "
        << cloud.size() << "\n";

    ply << "property float x\n";
    ply << "property float y\n";
    ply << "property float z\n";

    ply << "property uchar red\n";
    ply << "property uchar green\n";
    ply << "property uchar blue\n";

    ply << "end_header\n";

    ply << fixed << setprecision(6);

    for (const auto& p : cloud)
    {
        ply << p.x << " "
            << p.y << " "
            << p.z << " "
            << p.r << " "
            << p.g << " "
            << p.b << "\n";
    }

    ply.close();

    // 7. 深度图伪彩色可视化
    cv::Mat depth8;
    cv::Mat depthColor;

    depth.convertTo(
        depth8,
        CV_8U,
        255.0 / (maxDepth * depthFactor)
    );

    cv::applyColorMap(
        depth8,
        depthColor,
        cv::COLORMAP_TURBO
    );

    // 无效深度标记为黑色
    depthColor.setTo(
        cv::Scalar(0, 0, 0),
        depth == 0
    );

    cv::Mat comparison;

    cv::hconcat(
        rgb,
        depthColor,
        comparison
    );

    if (!cv::imwrite(
            "results/rgbd_comparison.jpg",
            comparison))
    {
        cerr << "Cannot save comparison!" << endl;
        return 1;
    }

    // 8. 输出统计结果
    cout << fixed << setprecision(6);

    cout << "\n====== Point Cloud Results ======\n";

    cout << "Total pixels: "
         << depth.total() << endl;

    cout << "Valid points: "
         << cloud.size() << endl;

    cout << "Invalid depth pixels: "
         << invalidCount << endl;

    cout << "Valid ratio: "
         << 100.0 * cloud.size() / depth.total()
         << " %" << endl;

    cout << "Min depth: "
         << minDepth << " m" << endl;

    cout << "Max depth: "
         << maxDepth << " m" << endl;

    cout << "Mean depth: "
         << sumDepth / cloud.size()
         << " m" << endl;

    cout << "\nSaved: results/pointcloud.ply\n";

    cout << "Saved: results/rgbd_comparison.jpg\n";

    return 0;
}
