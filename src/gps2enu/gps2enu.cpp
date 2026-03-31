/**
 * @file gps2enu.cpp
 * @brief GPS转ENU坐标系的ROS节点
 *
 * 功能：
 *   1. 订阅GPS话题（sensor_msgs/NavSatFix）
 *   2. 以第一帧有效GPS位置作为ENU坐标系原点
 *   3. 将后续GPS位置转换为相对于原点的ENU坐标（单位：米）
 *   4. 发布ENU坐标（geometry_msgs/PointStamped）
 *
 * 转换链路：GPS(lat,lon,alt) → ECEF(X,Y,Z) → ENU(e,n,u)
 */

#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <geometry_msgs/PointStamped.h>
#include <cmath>

// ============================================================
// WGS-84 椭球模型常量
// 地球并非完美的球体，而是一个椭球。WGS-84是GPS系统使用的标准椭球模型。
// ============================================================
constexpr double WGS84_A = 6378137.0;           // 长半轴（赤道半径），单位：米
constexpr double WGS84_E2 = 0.00669437999014;   // 第一偏心率的平方 e² = (a²-b²)/a²
                                              // 描述椭球"有多扁"，值越大越扁

// ============================================================
// 辅助函数：角度转弧度
// GPS给的经纬度是"度"为单位，三角函数需要"弧度"，所以需要转换
// ============================================================
inline double degToRad(double deg)
{
    return deg * M_PI / 180.0;
}

// ============================================================
// 核心函数1：大地坐标(GPS) → ECEF（地心地固直角坐标系）
//
// 输入：lat(纬度,度), lon(经度,度), alt(海拔,米)
// 输出：通过引用返回 ECEF 的 X, Y, Z（单位：米）
//
// 原理：
//   想象地球是一个椭球，地心是原点，X轴指向(0°N, 0°E)即本初子午线与赤道交点，
//   Y轴指向(0°N, 90°E)，Z轴指向北极。
//   已知一个点在椭球面上的经纬度和海拔，可以算出它在这个三维坐标系中的位置。
//
//   关键中间量 N（卯酉圈曲率半径）：
//   你可以理解为"在该纬度处，地球表面的局部曲率半径"。
//   纬度越高（越靠近极地），N越大，因为椭球在极地处更"平坦"。
// ============================================================
void geodeticToECEF(double lat, double lon, double alt,
                    double &x, double &y, double &z)
{
    double lat_rad = degToRad(lat);  // 纬度转弧度
    double lon_rad = degToRad(lon);  // 经度转弧度

    // 计算卯酉圈曲率半径 N
    // 公式：N = a / sqrt(1 - e² * sin²(lat))
    double sin_lat = std::sin(lat_rad);
    double N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat);

    // GPS点在ECEF坐标系中的位置
    // (N + alt) 是从地心到该点的"有效距离"在赤道方向上的分量
    x = (N + alt) * std::cos(lat_rad) * std::cos(lon_rad);
    y = (N + alt) * std::cos(lat_rad) * std::sin(lon_rad);
    // Z方向因为椭球压扁效应，有效半径是 N*(1-e²)
    z = (N * (1.0 - WGS84_E2) + alt) * sin_lat;
}

// ============================================================
// 核心函数2：ECEF差值 → ENU（东-北-天局部坐标）
//
// 输入：
//   dx, dy, dz  —— 当前点ECEF减去原点ECEF的差值
//   ref_lat, ref_lon —— 原点的经纬度（度）
// 输出：
//   e, n, u —— ENU坐标（米）
//
// 原理：
//   ECEF的差值(dx,dy,dz)描述了"当前点相对原点的三维偏移"，
//   但这个偏移是在地心坐标系下的，方向不直观。
//
//   我们需要把它"旋转"到原点处的局部坐标系：
//   - E轴（东）：沿纬线方向指向东
//   - N轴（北）：沿经线方向指向北
//   - U轴（天）：垂直地面指向天空
//
//   这个旋转就是一个3×3矩阵乘法，矩阵由原点的经纬度决定。
//   你可以理解为：站在原点上，"面朝北、右手东、头顶天"，
//   把地心坐标系下的偏移向量投影到这三个方向上。
// ============================================================
void ecefDiffToENU(double dx, double dy, double dz,
                   double ref_lat, double ref_lon,
                   double &e, double &n, double &u)
{
    double lat_rad = degToRad(ref_lat);
    double lon_rad = degToRad(ref_lon);

    double sin_lat = std::sin(lat_rad);
    double cos_lat = std::cos(lat_rad);
    double sin_lon = std::sin(lon_rad);
    double cos_lon = std::cos(lon_rad);

    // 旋转矩阵的三行分别对应 E、N、U 方向
    // 第1行（E方向）：[-sin(lon),  cos(lon),  0       ]
    // 第2行（N方向）：[-sin(lat)*cos(lon), -sin(lat)*sin(lon), cos(lat)]
    // 第3行（U方向）：[ cos(lat)*cos(lon),  cos(lat)*sin(lon), sin(lat)]
    e = -sin_lon * dx + cos_lon * dy;
    n = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz;
    u =  cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz;
}

// ============================================================
// GPS到ENU转换器类
// 封装了原点管理、坐标转换、ROS话题订阅与发布
// ============================================================
class GpsToEnuConverter
{
public:
    GpsToEnuConverter(ros::NodeHandle &nh)
    {
        // ---------- 从参数服务器读取话题名（支持运行时配置） ----------
        std::string gps_topic, enu_topic;
        nh.param<std::string>("gps_topic", gps_topic, "/uav3/mavros/global_position/global");
        nh.param<std::string>("enu_topic", enu_topic, "/gps/enu");

        // ---------- 设置订阅者和发布者 ----------
        // 订阅GPS原始数据，队列长度10，回调函数是gpsCallback
        gps_sub_ = nh.subscribe(gps_topic, 10,
                                &GpsToEnuConverter::gpsCallback, this);
        // 发布ENU坐标结果
        enu_pub_ = nh.advertise<geometry_msgs::PointStamped>(enu_topic, 10);

        // ---------- 初始化状态 ----------
        origin_set_ = false;  // 还没有设定原点

        ROS_INFO("GPS to ENU converter started.");
        ROS_INFO("  Subscribing to: %s", gps_topic.c_str());
        ROS_INFO("  Publishing to:  %s", enu_topic.c_str());
        ROS_INFO("Waiting for first valid GPS fix to set origin...");
    }

private:
    // ============================================================
    // GPS回调函数 —— 每收到一帧GPS数据就会被调用
    // ============================================================
    void gpsCallback(const sensor_msgs::NavSatFix::ConstPtr &msg)
    {
        // ---------- 第1步：检查GPS数据有效性 ----------
        // status.status >= 0 表示有卫星定位
        // STATUS_NO_FIX = -1 表示没有定位，这种数据要丢弃
        if (msg->status.status < sensor_msgs::NavSatStatus::STATUS_FIX)
        {
            ROS_WARN_THROTTLE(5.0, "GPS has no fix yet, skipping...");
            return;
        }

        // 经纬度为0通常意味着GPS还没初始化完成
        if (msg->latitude == 0.0 && msg->longitude == 0.0)
        {
            ROS_WARN_THROTTLE(5.0, "GPS lat/lon are both 0, skipping...");
            return;
        }

        // ---------- 第2步：如果还没设原点，就用当前帧作为原点 ----------
        if (!origin_set_)
        {
            // 保存原点的大地坐标
            origin_lat_ = msg->latitude;
            origin_lon_ = msg->longitude;
            origin_alt_ = msg->altitude;

            // 预先算好原点的ECEF坐标（后面每帧都要用，算一次就够了）
            geodeticToECEF(origin_lat_, origin_lon_, origin_alt_,
                           origin_ecef_x_, origin_ecef_y_, origin_ecef_z_);

            origin_set_ = true;

            ROS_INFO("=== ENU origin set ===");
            ROS_INFO("  Latitude:  %.8f deg", origin_lat_);
            ROS_INFO("  Longitude: %.8f deg", origin_lon_);
            ROS_INFO("  Altitude:  %.3f m", origin_alt_);
            return;  // 原点帧本身的ENU就是(0,0,0)，不需要发布
        }

        // ---------- 第3步：当前GPS → ECEF ----------
        double cur_ecef_x, cur_ecef_y, cur_ecef_z;
        geodeticToECEF(msg->latitude, msg->longitude, msg->altitude,
                       cur_ecef_x, cur_ecef_y, cur_ecef_z);

        // ---------- 第4步：ECEF差值 ----------
        // 当前点的ECEF减去原点的ECEF，得到地心坐标系下的偏移
        double dx = cur_ecef_x - origin_ecef_x_;
        double dy = cur_ecef_y - origin_ecef_y_;
        double dz = cur_ecef_z - origin_ecef_z_;

        // ---------- 第5步：ECEF差值 → ENU ----------
        double east, north, up;
        ecefDiffToENU(dx, dy, dz, origin_lat_, origin_lon_,
                      east, north, up);

        // ---------- 第6步：构造并发布ENU消息 ----------
        geometry_msgs::PointStamped enu_msg;
        enu_msg.header.stamp = msg->header.stamp;  // 保持与GPS相同的时间戳
        enu_msg.header.frame_id = "enu";            // 坐标系名称
        enu_msg.point.x = east;   // E：东方向偏移（米）
        enu_msg.point.y = north;  // N：北方向偏移（米）
        enu_msg.point.z = up;     // U：向上偏移（米）

        enu_pub_.publish(enu_msg);

        // 每5秒打印一次当前ENU坐标，方便调试
        ROS_INFO_THROTTLE(5.0, "ENU: E=%.3f m, N=%.3f m, U=%.3f m",
                          east, north, up);
    }

    // ---- ROS通信对象 ----
    ros::Subscriber gps_sub_;   // GPS话题订阅者
    ros::Publisher  enu_pub_;   // ENU话题发布者

    // ---- 原点相关状态 ----
    bool   origin_set_;         // 是否已经设定了原点
    double origin_lat_;         // 原点纬度（度）
    double origin_lon_;         // 原点经度（度）
    double origin_alt_;         // 原点海拔（米）
    double origin_ecef_x_;      // 原点ECEF X（米）
    double origin_ecef_y_;      // 原点ECEF Y（米）
    double origin_ecef_z_;      // 原点ECEF Z（米）
};

// ============================================================
// 主函数
// ============================================================
int main(int argc, char **argv)
{
    // 初始化ROS节点，节点名为 "gps_to_enu_node"
    ros::init(argc, argv, "gps_to_enu_node");
    ros::NodeHandle nh("~");  // 使用私有命名空间，方便参数隔离

    // 创建转换器对象（构造函数中完成订阅和发布的设置）
    GpsToEnuConverter converter(nh);

    // ros::spin() 会让程序进入循环，持续处理回调
    // 直到 Ctrl+C 或 ros::shutdown() 被调用
    ros::spin();

    return 0;
}
