#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/crop_box.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/common/transforms.h>
#include <pcl/surface/grid_projection.h>
#include <iostream>
#include <vector>
#include <memory>
#include <cmath>

// 形变分析器类
class DeformationAnalyzer {
public:
    using PointT = pcl::PointXYZ;
    using PointCloudT = pcl::PointCloud<PointT>;

    struct ROIParams {
        float min_x, max_x;
        float min_y, max_y;
        float min_z, max_z;

        ROIParams(float x1, float x2, float y1, float y2, float z1, float z2)
            : min_x(x1), max_x(x2), min_y(y1), max_y(y2), min_z(z1), max_z(z2) {
        }
    };

    struct VolumeResult {
        double excavation_volume;  // 挖方量 (沉降)
        double fill_volume;        // 填方量 (上升)
        double net_volume;         // 净体积变化
    };

    DeformationAnalyzer() : grid_resolution_(1.0) {}

    // 设置ROI区域参数
    void setROIParams(const ROIParams& roi) {
        roi_ = roi;
    }

    // 设置栅格分辨率
    void setGridResolution(double resolution) {
        grid_resolution_ = resolution;
    }

    // 提取ROI区域
    PointCloudT::Ptr extractROI(const PointCloudT::Ptr& input_cloud) {
        pcl::CropBox<PointT> crop_filter;
        crop_filter.setInputCloud(input_cloud);
        crop_filter.setMin(Eigen::Vector4f(roi_.min_x, roi_.min_y, roi_.min_z, 1.0));
        crop_filter.setMax(Eigen::Vector4f(roi_.max_x, roi_.max_y, roi_.max_z, 1.0));

        PointCloudT::Ptr roi_cloud(new PointCloudT);
        crop_filter.filter(*roi_cloud);

        std::cout << "ROI提取完成: 输入点数=" << input_cloud->size()
            << ", 输出点数=" << roi_cloud->size() << std::endl;

        return roi_cloud;
    }

    // 2.5D体积计算（主要形变分析方法）
    VolumeResult calculateVolumeChange2_5D(const PointCloudT::Ptr& cloud1,
        const PointCloudT::Ptr& cloud2) {
        // 确定网格范围
        float min_x = roi_.min_x, max_x = roi_.max_x;
        float min_y = roi_.min_y, max_y = roi_.max_y;

        // 计算网格尺寸
        int grid_cols = std::ceil((max_x - min_x) / grid_resolution_);
        int grid_rows = std::ceil((max_y - min_y) / grid_resolution_);

        std::cout << "网格划分: " << grid_cols << " x " << grid_rows
            << ", 分辨率: " << grid_resolution_ << "m" << std::endl;

        // 创建高程网格
        std::vector<std::vector<float>> elevation1(grid_rows, std::vector<float>(grid_cols, 0.0f));
        std::vector<std::vector<float>> elevation2(grid_rows, std::vector<float>(grid_cols, 0.0f));
        std::vector<std::vector<int>> count1(grid_rows, std::vector<int>(grid_cols, 0));
        std::vector<std::vector<int>> count2(grid_rows, std::vector<int>(grid_cols, 0));

        // 构建第一期点云高程网格（取平均高程）
        buildElevationGrid(cloud1, elevation1, count1, min_x, min_y, grid_rows, grid_cols);

        // 构建第二期点云高程网格
        buildElevationGrid(cloud2, elevation2, count2, min_x, min_y, grid_rows, grid_cols);

        // 计算体积变化
        return calculateVolumeFromGrids(elevation1, elevation2, count1, count2, grid_rows, grid_cols);
    }

    // 可视化形变结果
    void visualizeDeformation(const PointCloudT::Ptr& cloud1,
        const PointCloudT::Ptr& cloud2,
        const VolumeResult& result) {
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("形变分析结果"));
        viewer->setBackgroundColor(1, 1, 1);

        // 显示第一期点云（灰色）
        pcl::visualization::PointCloudColorHandlerCustom<PointT> color1(cloud1, 128, 128, 128);
        viewer->addPointCloud<PointT>(cloud1, color1, "cloud1");
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud1");

        // 显示第二期点云（彩色，根据高程）
        pcl::visualization::PointCloudColorHandlerGenericField<PointT> color2(cloud2, "z");
        viewer->addPointCloud<PointT>(cloud2, color2, "cloud2");
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud2");

        // 添加文本信息
        std::stringstream ss;
        ss << "形变分析结果:\n";
        ss << "挖方量(沉降): " << result.excavation_volume << " m³\n";
        ss << "填方量(上升): " << result.fill_volume << " m³\n";
        ss << "净体积变化: " << result.net_volume << " m³";

        viewer->addText(ss.str(), 10, 20, 16, 0, 0, 0, "results");

        // 添加坐标系
        viewer->addCoordinateSystem(10.0);

        std::cout << "\n=== 形变分析结果 ===" << std::endl;
        std::cout << "挖方量(沉降): " << result.excavation_volume << " 立方米" << std::endl;
        std::cout << "填方量(上升): " << result.fill_volume << " 立方米" << std::endl;
        std::cout << "净体积变化: " << result.net_volume << " 立方米" << std::endl;

        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
        }
    }

private:
    ROIParams roi_{ 0, 100, 0, 100, -10, 50 };  // 默认ROI参数
    double grid_resolution_;

    void buildElevationGrid(const PointCloudT::Ptr& cloud,
        std::vector<std::vector<float>>& elevation,
        std::vector<std::vector<int>>& count,
        float min_x, float min_y,
        int grid_rows, int grid_cols) {
        for (const auto& point : cloud->points) {
            int col = std::floor((point.x - min_x) / grid_resolution_);
            int row = std::floor((point.y - min_y) / grid_resolution_);

            if (col >= 0 && col < grid_cols && row >= 0 && row < grid_rows) {
                elevation[row][col] += point.z;
                count[row][col]++;
            }
        }

        // 计算平均高程
        for (int i = 0; i < grid_rows; ++i) {
            for (int j = 0; j < grid_cols; ++j) {
                if (count[i][j] > 0) {
                    elevation[i][j] /= count[i][j];
                }
                else {
                    elevation[i][j] = std::numeric_limits<float>::quiet_NaN();
                }
            }
        }
    }

    VolumeResult calculateVolumeFromGrids(const std::vector<std::vector<float>>& elev1,
        const std::vector<std::vector<float>>& elev2,
        const std::vector<std::vector<int>>& count1,
        const std::vector<std::vector<int>>& count2,
        int grid_rows, int grid_cols) {
        VolumeResult result{ 0.0, 0.0, 0.0 };
        double cell_area = grid_resolution_ * grid_resolution_;
        int valid_cells = 0;

        for (int i = 0; i < grid_rows; ++i) {
            for (int j = 0; j < grid_cols; ++j) {
                // 只有两期都有数据的网格才参与计算
                if (count1[i][j] > 0 && count2[i][j] > 0) {
                    float height_diff = elev2[i][j] - elev1[i][j];
                    double volume_change = height_diff * cell_area;

                    if (volume_change < 0) {
                        result.excavation_volume += std::abs(volume_change);  // 沉降
                    }
                    else {
                        result.fill_volume += volume_change;  // 上升
                    }

                    result.net_volume += volume_change;
                    valid_cells++;
                }
            }
        }

        std::cout << "有效计算网格数: " << valid_cells << std::endl;
        return result;
    }
};

int main() {
    // 初始化形变分析器
    DeformationAnalyzer analyzer;

    // === 参数设置区域 ===
    // 1. ROI区域参数设置（可根据实际需要调整）
    DeformationAnalyzer::ROIParams roi(50.0f, 150.0f,   // x范围
                                       30.0f, 120.0f,   // y范围  
                                       -5.0f, 40.0f);   // z范围

    // 2. 栅格分辨率设置
    double grid_resolution = 2.0;  // 2米分辨率

    // 3. 点云文件路径（请根据实际文件路径修改）
    std::string cloud1_path = "D:/pointcloud_data/period1_ground.pcd";
    std::string cloud2_path = "D:/pointcloud_data/period2_ground.pcd";

    analyzer.setROIParams(roi);
    analyzer.setGridResolution(grid_resolution);

    try {
        // 加载点云数据
        DeformationAnalyzer::PointCloudT::Ptr cloud1(new DeformationAnalyzer::PointCloudT);
        DeformationAnalyzer::PointCloudT::Ptr cloud2(new DeformationAnalyzer::PointCloudT);

        if (pcl::io::loadPCDFile<DeformationAnalyzer::PointT>(cloud1_path, *cloud1) == -1) {
            std::cerr << "错误: 无法加载第一期点云文件: " << cloud1_path << std::endl;
            return -1;
        }

        if (pcl::io::loadPCDFile<DeformationAnalyzer::PointT>(cloud2_path, *cloud2) == -1) {
            std::cerr << "错误: 无法加载第二期点云文件: " << cloud2_path << std::endl;
            return -1;
        }

        std::cout << "点云加载成功:" << std::endl;
        std::cout << "第一期点数: " << cloud1->size() << std::endl;
        std::cout << "第二期点数: " << cloud2->size() << std::endl;

        // 提取ROI区域
        auto roi_cloud1 = analyzer.extractROI(cloud1);
        auto roi_cloud2 = analyzer.extractROI(cloud2);

        // 进行形变分析
        auto volume_result = analyzer.calculateVolumeChange2_5D(roi_cloud1, roi_cloud2);

        // 可视化结果
        analyzer.visualizeDeformation(roi_cloud1, roi_cloud2, volume_result);

    }
    catch (const std::exception& e) {
        std::cerr << "程序异常: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}