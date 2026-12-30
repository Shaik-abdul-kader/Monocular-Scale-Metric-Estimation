// =========================================================
// ALIGNED + BIAS (3D) METRIC SCALE FOR MONOCULAR ODOMETRY
// =========================================================
//
// Estimates the metric scale of a monocular visual odometry from
// an IMU and publishes the scaled odometry as nav_msgs/Odometry.
//
// Scale is estimated from velocity-free second differences.
// For three odometry stamps t0 < t1 < t2 and r = (t2-t0)/(t1-t0):
//
//   VO  : d_vo  = (p2 - p0) - r * (p1 - p0)
//   IMU : d_imu = P2 - r * P1
//
// P1, P2 are IMU positions at t1, t2 integrated from t0 with zero
// initial velocity in the gravity-aligned world frame. The unknown
// velocity at t0 cancels exactly in both.
//
// Per window k the model is
//
//   d_imu_k = lambda * R * d_vo_k + c_k * b
//
//   lambda : metric scale
//   R      : constant rotation VO world -> gravity world
//   b      : constant world-frame acceleration bias
//            (accelerometer bias or attitude error leaking gravity)
//   c_k    : 0.5 * (t2 - t0) * (t2 - t1), the second difference a
//            constant acceleration of 1 m/s^2 produces
//
// b is eliminated by removing the c_k component from both sides,
// leaving a scaled Procrustes problem solved in closed form by SVD
// (Umeyama). Only running sums are kept, so each update is O(1).
//
// The camera-IMU lever arm is neglected.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <chrono>


// Smallest norm accepted for a displacement
constexpr double MIN_NORM = 1e-9;

// Largest allowed gap between two IMU samples in seconds.
// A window containing a larger gap is rejected.
constexpr double MAX_IMU_DT = 0.1;

// Odometry messages wait for IMU data covering their stamp.
// If this many are waiting, the oldest is processed anyway.
constexpr size_t MAX_PENDING_ODOM = 100;

// Upper bound on buffered IMU samples
constexpr size_t MAX_IMU_BUFFER = 20000;

// Window pairs needed before a scale is reported
constexpr size_t MIN_PAIRS = 5;

// Estimates used for the stability flag
constexpr size_t STABILITY_WINDOW = 30;


// ---------------------------------------------------------
// IMU sample with its attitude
// ---------------------------------------------------------

struct ImuSample
{
    int64_t stamp_ns;
    
    Eigen::Vector3d acc;
    Eigen::Quaterniond q;
};


// ---------------------------------------------------------
// Aligned scale estimator with constant acceleration bias
// ---------------------------------------------------------

class AlignedScaleEstimator
{
public:

    // forgetting < 1 slowly discounts old windows (scale drift)
    void add(const Eigen::Vector3d &d_imu, const Eigen::Vector3d &d_vo, double c, double forgetting)
    {
        Scc_ *= forgetting;
        Sca_ *= forgetting;
        Scb_ *= forgetting;
        Sab_ *= forgetting;
        Sbb_ *= forgetting;

        Scc_ += c * c;
        Sca_ += c * d_imu;
        Scb_ += c * d_vo;
        Sab_ += d_imu * d_vo.transpose();
        Sbb_ += d_vo.squaredNorm();

        ++count_;
    }

    size_t count() const { return count_; }

    // Returns false if there is not enough excitation yet
    bool solve(double &lambda, Eigen::Matrix3d &R, Eigen::Vector3d &bias) const
    {
        if (count_ < MIN_PAIRS || Scc_ <= 0.0)
            return false;

        // Sums with the bias regressor projected out
        const Eigen::Matrix3d H = Sab_ - Sca_ * Scb_.transpose() / Scc_;
        const double bb = Sbb_ - Scb_.squaredNorm() / Scc_;

        if (bb <= MIN_NORM)
            return false;

        Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);

        // Force a proper rotation (det = +1)
        Eigen::Matrix3d S = Eigen::Matrix3d::Identity();
        if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0)
            S(2, 2) = -1.0;

        R = svd.matrixU() * S * svd.matrixV().transpose();

        lambda = (svd.singularValues().asDiagonal() * S).trace() / bb;

        bias = (Sca_ - lambda * R * Scb_) / Scc_;

        return std::isfinite(lambda) && lambda > 0.0;
    }

private:

    double Scc_ = 0.0;
    Eigen::Vector3d Sca_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d Scb_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d Sab_ = Eigen::Matrix3d::Zero();
    double Sbb_ = 0.0;
    size_t count_ = 0;
};


// =========================================================
// NODE
// =========================================================

class AlignedScaleOdom : public rclcpp::Node
{
public:

    AlignedScaleOdom() : Node("aligned_scale_odom")
    {
        // -------------------------------------------------
        // Parameters
        // -------------------------------------------------

        const std::string imu_topic = declare_parameter<std::string>("imu_topic", "/cube/imu");
        const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/monocular/odom");
        const std::string metric_odom_topic = declare_parameter<std::string>("metric_odom_topic", "/metric_odom");

        // Odometry frames between t0, t1 and t2.
        // About 36 frames (~6 s at 13 Hz) worked on flight data;
        // short windows have too little acceleration signal.
        window_frames_ = declare_parameter<int>("window_frames", 36);

        // Minimum |d_imu| in metres for a window to be used
        min_imu_displacement_ = declare_parameter<double>("min_imu_displacement", 0.005);

        gravity_ = declare_parameter<double>("gravity", 9.80665);

        // 1.0 = use all history (constant scale). E.g. 0.999 lets
        // the estimate follow slow monocular scale drift.
        forgetting_ = declare_parameter<double>("forgetting", 1.0);

        // Scale is flagged stable once the last STABILITY_WINDOW
        // estimates agree within this relative spread
        stability_threshold_ = declare_parameter<double>("stability_threshold", 0.02);

        // Publish only after the scale is flagged stable
        publish_only_when_stable_ = declare_parameter<bool>("publish_only_when_stable", false);

        // false: metric odometry in the VO world frame (VO axes,
        //        metric units)
        // true : rotated into the gravity-aligned IMU world frame
        //        with the estimated rotation R
        rotate_to_gravity_frame_ = declare_parameter<bool>("rotate_to_gravity_frame", false);

        // Empty = copy the frame ids of the input odometry
        frame_id_ = declare_parameter<std::string>("frame_id", "");
        child_frame_id_ = declare_parameter<std::string>("child_frame_id", "");

        // Empty = no CSV output
        const std::string csv_path = declare_parameter<std::string>("csv_path", "");

        if (window_frames_ < 1)
            throw std::invalid_argument("window_frames must be at least 1.");

        if (forgetting_ <= 0.0 || forgetting_ > 1.0)
            throw std::invalid_argument("forgetting must be in (0, 1].");

        // -------------------------------------------------
        // CSV
        // -------------------------------------------------

        if (!csv_path.empty())
        {
            csv_.open(csv_path, std::ios::out | std::ios::trunc);

            if (!csv_.is_open())
                throw std::runtime_error("Unable to open CSV file: " + csv_path);

            csv_ << "timestamp,lambda,x,y,z,qx,qy,qz,qw," "bias_x,bias_y,bias_z,stable\n";
            csv_ << std::fixed << std::setprecision(9);
        }

        // -------------------------------------------------
        // Publisher and subscribers
        // -------------------------------------------------

        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(metric_odom_topic, rclcpp::QoS(10));

        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            imu_topic,
            rclcpp::SensorDataQoS(),
            std::bind(&AlignedScaleOdom::imuCallback, this, std::placeholders::_1));

        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic,
            rclcpp::QoS(10),
            std::bind(&AlignedScaleOdom::odomCallback, this, std::placeholders::_1));

        RCLCPP_INFO(
            get_logger(),
            "IMU: %s, VO odometry: %s -> metric odometry: %s",
            imu_topic.c_str(), odom_topic.c_str(), metric_odom_topic.c_str());

        RCLCPP_INFO(
            get_logger(),
            "Window: %d frames, min IMU displacement: %.4f m, gravity: %.5f, "
            "forgetting: %.4f, gravity frame output: %s",
            window_frames_, min_imu_displacement_, gravity_, forgetting_,
            rotate_to_gravity_frame_ ? "yes" : "no");
    }


private:

    static int64_t toNanoseconds(const builtin_interfaces::msg::Time &t)
    {
        return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
    }

    Eigen::Vector3d worldAcceleration(const ImuSample &s) const
    {
        return s.q * s.acc - Eigen::Vector3d(0.0, 0.0, gravity_);
    }


    // Linear interpolation of the buffered IMU at stamp_ns (slerp
    // for the attitude). Fails outside the buffer or inside a gap
    // longer than MAX_IMU_DT.
    bool interpolateImu(int64_t stamp_ns, ImuSample &out) const
    {
        const auto it = std::lower_bound(imu_buffer_.begin(), imu_buffer_.end(), stamp_ns,
            							[](const ImuSample &s, int64_t t) { return s.stamp_ns < t; });

        if (it == imu_buffer_.end())
            return false;

        if (it->stamp_ns == stamp_ns)
        {
            out = *it;
            return true;
        }

        if (it == imu_buffer_.begin())
            return false;

        const ImuSample &before = *(it - 1);
        const ImuSample &after = *it;

        const double gap = static_cast<double>(after.stamp_ns - before.stamp_ns) * 1e-9;

        if (gap > MAX_IMU_DT)
            return false;

        const double alpha = static_cast<double>(stamp_ns - before.stamp_ns) / static_cast<double>(after.stamp_ns - before.stamp_ns);

        out.stamp_ns = stamp_ns;
        out.acc = (1.0 - alpha) * before.acc + alpha * after.acc;
        out.q = before.q.slerp(alpha, after.q);

        return true;
    }


    // Double-integrates gravity-free world acceleration from t0 with
    // zero initial position and velocity; returns positions at t1, t2.
    bool integrateImuWindow(int64_t t0_ns, int64_t t1_ns, int64_t t2_ns, Eigen::Vector3d &P1, Eigen::Vector3d &P2) const
    {
        ImuSample s0, s1, s2;

        if (!interpolateImu(t0_ns, s0) || !interpolateImu(t1_ns, s1) || !interpolateImu(t2_ns, s2))
        {
            RCLCPP_WARN(get_logger(), "IMU data does not cover the window or has a gap. Window rejected.");
            return false;
        }

        std::vector<ImuSample> samples;
        samples.push_back(s0);

        for (const ImuSample &s : imu_buffer_)
            if (s.stamp_ns > t0_ns && s.stamp_ns < t1_ns)
                samples.push_back(s);

        const size_t mid_index = samples.size();
        samples.push_back(s1);

        for (const ImuSample &s : imu_buffer_)
            if (s.stamp_ns > t1_ns && s.stamp_ns < t2_ns)
                samples.push_back(s);

        samples.push_back(s2);

        Eigen::Vector3d P = Eigen::Vector3d::Zero();
        Eigen::Vector3d V = Eigen::Vector3d::Zero();
        Eigen::Vector3d a_prev = worldAcceleration(samples[0]);

        P1 = Eigen::Vector3d::Zero();

        for (size_t i = 1; i < samples.size(); ++i)
        {
            const double dt =
                static_cast<double>(samples[i].stamp_ns - samples[i - 1].stamp_ns) * 1e-9;

            if (dt > MAX_IMU_DT)
            {
            	RCLCPP_WARN(get_logger(), "IMU gap of %.6f s inside window. Window rejected.", dt);
                return false;
            }

            const Eigen::Vector3d a_cur = worldAcceleration(samples[i]);

            if (dt > 0.0)
            {
                // Midpoint acceleration
                const Eigen::Vector3d a = 0.5 * (a_prev + a_cur);
                P += V * dt + 0.5 * a * dt * dt;
                V += a * dt;
            }

            a_prev = a_cur;

            if (i == mid_index)
                P1 = P;
        }

        P2 = P;
        return true;
    }

    void pruneImuBuffer(int64_t stamp_ns)
    {
        while (imu_buffer_.size() >= 2 && imu_buffer_[1].stamp_ns <= stamp_ns)
            imu_buffer_.pop_front();
    }


    // =====================================================
    // IMU CALLBACK
    // =====================================================

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        const Eigen::Vector3d accel(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
        Eigen::Quaterniond attitude(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);

        if (msg->orientation_covariance[0] == -1.0 || !attitude.coeffs().allFinite() || attitude.norm() < 1e-6)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,"IMU message has no orientation. It is needed to remove gravity.");
            return;
        }

        if (!accel.allFinite())
            return;

        attitude.normalize();

        const int64_t stamp_ns = toNanoseconds(msg->header.stamp);

        if (!imu_buffer_.empty() && stamp_ns <= imu_buffer_.back().stamp_ns)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,"Out-of-order or duplicate IMU stamp dropped.");
            return;
        }

        imu_buffer_.push_back(ImuSample{stamp_ns, accel, attitude});

        if (imu_buffer_.size() > MAX_IMU_BUFFER)
            imu_buffer_.pop_front();

        processPendingOdom();
    }


    // =====================================================
    // ODOMETRY CALLBACK
    // =====================================================

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        odom_queue_.push_back(msg);
        processPendingOdom();
    }


    void processPendingOdom()
    {
        while (!odom_queue_.empty())
        {
            const int64_t stamp_ns = toNanoseconds(odom_queue_.front()->header.stamp);

            const bool imu_ready = !imu_buffer_.empty() && imu_buffer_.back().stamp_ns >= stamp_ns;

            if (!imu_ready && odom_queue_.size() <= MAX_PENDING_ODOM)
                return;

            const auto msg = odom_queue_.front();
            odom_queue_.pop_front();
            processOdom(msg);
        }
    }


    // =====================================================
    // SCALE UPDATE FROM ONE WINDOW
    // =====================================================

    void updateScale()
    {
        const size_t N = static_cast<size_t>(window_frames_);

        if (odom_history_.size() < 2 * N + 1)
            return;

        const OdomPoint &o0 = odom_history_[odom_history_.size() - 1 - 2 * N];
        const OdomPoint &o1 = odom_history_[odom_history_.size() - 1 - N];
        const OdomPoint &o2 = odom_history_.back();

        const double T02 = static_cast<double>(o2.stamp_ns - o0.stamp_ns) * 1e-9;
        const double T01 = static_cast<double>(o1.stamp_ns - o0.stamp_ns) * 1e-9;
        const double T12 = static_cast<double>(o2.stamp_ns - o1.stamp_ns) * 1e-9;

        if (T01 <= 0.0 || T12 <= 0.0)
            return;

        const double r = T02 / T01;

        // Second difference of a constant 1 m/s^2 acceleration
        const double c_bias = 0.5 * T02 * T12;

        Eigen::Vector3d P1, P2;

        if (!integrateImuWindow(o0.stamp_ns, o1.stamp_ns, o2.stamp_ns, P1, P2))
            return;

        const Eigen::Vector3d d_imu = P2 - r * P1;
        const Eigen::Vector3d d_vo =
            (o2.position - o0.position) - r * (o1.position - o0.position);

        if (!d_imu.allFinite() || !d_vo.allFinite() || d_imu.norm() < min_imu_displacement_ || d_vo.norm() < MIN_NORM)
        {
            RCLCPP_DEBUG(get_logger(),"Window rejected: IMU %.6f m (min %.6f), VO %.9f",d_imu.norm(), min_imu_displacement_, d_vo.norm());
            return;
        }

        estimator_.add(d_imu, d_vo, c_bias, forgetting_);

        double lambda = 0.0;
        Eigen::Matrix3d R;
        Eigen::Vector3d bias;

        if (!estimator_.solve(lambda, R, bias))
        {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Collecting window pairs: %zu / %zu", estimator_.count(), MIN_PAIRS);
            return;
        }

        lambda_ = lambda;
        R_vo_to_world_ = R;
        bias_ = bias;
        have_lambda_ = true;

        // Stability: relative spread of the recent estimates
        lambda_history_.push_back(lambda);
        if (lambda_history_.size() > STABILITY_WINDOW)
            lambda_history_.pop_front();

        if (lambda_history_.size() >= STABILITY_WINDOW)
        {
            const auto [mn, mx] = std::minmax_element(lambda_history_.begin(), lambda_history_.end());
            spread_ = (*mx - *mn) / lambda;
            stable_ = spread_ < stability_threshold_;
        }
        else
        {
            spread_ = 1.0;
            stable_ = false;
        }

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Scale %.4f  (pairs %zu, spread %.2f %% %s)  "
            "bias [%.4f %.4f %.4f] m/s^2",
            lambda_, estimator_.count(), 100.0 * spread_,
            stable_ ? "STABLE" : "settling",
            bias_.x(), bias_.y(), bias_.z());
    }


    // =====================================================
    // ODOMETRY PROCESSING
    // =====================================================

    void processOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const Eigen::Vector3d position(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);

        Eigen::Quaterniond orientation(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);

        if (!position.allFinite() || !orientation.coeffs().allFinite() || orientation.norm() < 1e-6)
        {
            RCLCPP_WARN(get_logger(), "Invalid odometry message.");
            return;
        }

        orientation.normalize();

        const int64_t stamp_ns = toNanoseconds(msg->header.stamp);

        // -------------------------------------------------
        // First message
        // -------------------------------------------------

        if (!have_previous_odom_)
        {
            previous_position_ = position;
            previous_stamp_ns_ = stamp_ns;
            first_position_ = position;
            have_previous_odom_ = true;

            odom_history_.push_back({stamp_ns, position});
            pruneImuBuffer(stamp_ns);

            RCLCPP_INFO(get_logger(), "First odometry received.");
            return;
        }

        const double dt = static_cast<double>(stamp_ns - previous_stamp_ns_) * 1e-9;

        if (dt <= 0.0)
        {
            RCLCPP_WARN(get_logger(), "Invalid odometry stamp interval: %.6f s", dt);
            return;
        }

        const Eigen::Vector3d delta = position - previous_position_;

        odom_history_.push_back({stamp_ns, position});

        // -------------------------------------------------
        // Scale estimate
        // -------------------------------------------------

        updateScale();

        if (odom_history_.size() > 2 * static_cast<size_t>(window_frames_))
            odom_history_.pop_front();

        // Keep IMU from the start of the oldest window onwards
        pruneImuBuffer(odom_history_.front().stamp_ns);

        previous_position_ = position;
        previous_stamp_ns_ = stamp_ns;

        // -------------------------------------------------
        // Metric position and velocity
        // -------------------------------------------------

        if (!have_lambda_)
            return;

        // Rotation applied to VO vectors on output
        const Eigen::Matrix3d R_out =
            rotate_to_gravity_frame_ ? R_vo_to_world_ : Eigen::Matrix3d::Identity();

        if (!metric_initialized_)
        {
            // Scale all VO motion since the first message so the
            // motion before the first estimate is not lost
            metric_position_ = lambda_ * R_out * (position - first_position_);
            metric_initialized_ = true;
        }
        else
        {
            // Latest scale applied to each new increment
            metric_position_ += lambda_ * R_out * delta;
        }

        const Eigen::Vector3d velocity_world = lambda_ * R_out * delta / dt;

        const Eigen::Quaterniond orientation_out = (Eigen::Quaterniond(R_out) * orientation).normalized();

        if (csv_.is_open())
        {
            csv_ << static_cast<double>(stamp_ns) * 1e-9 << ","
                 << lambda_ << ","
                 << metric_position_.x() << ","
                 << metric_position_.y() << ","
                 << metric_position_.z() << ","
                 << orientation_out.x() << ","
                 << orientation_out.y() << ","
                 << orientation_out.z() << ","
                 << orientation_out.w() << ","
                 << bias_.x() << ","
                 << bias_.y() << ","
                 << bias_.z() << ","
                 << (stable_ ? 1 : 0) << "\n";
            csv_.flush();
        }

        if (publish_only_when_stable_ && !stable_)
            return;

        // -------------------------------------------------
        // Publish
        // -------------------------------------------------

        nav_msgs::msg::Odometry out;

        out.header.stamp = msg->header.stamp;
        out.header.frame_id = frame_id_.empty() ? msg->header.frame_id : frame_id_;
        out.child_frame_id = child_frame_id_.empty() ? msg->child_frame_id : child_frame_id_;

        out.pose.pose.position.x = metric_position_.x();
        out.pose.pose.position.y = metric_position_.y();
        out.pose.pose.position.z = metric_position_.z();

        out.pose.pose.orientation.x = orientation_out.x();
        out.pose.pose.orientation.y = orientation_out.y();
        out.pose.pose.orientation.z = orientation_out.z();
        out.pose.pose.orientation.w = orientation_out.w();

        // nav_msgs/Odometry twist is expressed in the child frame
        const Eigen::Vector3d velocity_body = orientation_out.inverse() * velocity_world;

        out.twist.twist.linear.x = velocity_body.x();
        out.twist.twist.linear.y = velocity_body.y();
        out.twist.twist.linear.z = velocity_body.z();

        // Angular velocity is in the body frame and does not depend
        // on the scale or the world frame: passed through unchanged
        out.twist.twist.angular = msg->twist.twist.angular;

        odom_pub_->publish(out);
    }


    // =====================================================
    // ROS INTERFACES
    // =====================================================

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;


    // =====================================================
    // PARAMETERS
    // =====================================================

    int window_frames_ = 36;
    double min_imu_displacement_ = 0.005;
    double gravity_ = 9.80665;
    double forgetting_ = 1.0;
    double stability_threshold_ = 0.02;
    bool publish_only_when_stable_ = false;
    bool rotate_to_gravity_frame_ = false;
    std::string frame_id_;
    std::string child_frame_id_;


    // =====================================================
    // IMU STATE
    // =====================================================

    std::deque<ImuSample> imu_buffer_;
    std::deque<nav_msgs::msg::Odometry::SharedPtr> odom_queue_;


    // =====================================================
    // ODOMETRY STATE
    // =====================================================

    struct OdomPoint
    {
        int64_t stamp_ns;
        Eigen::Vector3d position;
    };

    // Last 2 * window_frames + 1 odometry positions
    std::deque<OdomPoint> odom_history_;

    bool have_previous_odom_ = false;
    Eigen::Vector3d previous_position_ = Eigen::Vector3d::Zero();
    int64_t previous_stamp_ns_ = 0;
    Eigen::Vector3d first_position_ = Eigen::Vector3d::Zero();


    // =====================================================
    // SCALE STATE
    // =====================================================

    AlignedScaleEstimator estimator_;

    double lambda_ = 0.0;
    Eigen::Matrix3d R_vo_to_world_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d bias_ = Eigen::Vector3d::Zero();
    bool have_lambda_ = false;

    std::deque<double> lambda_history_;
    double spread_ = 1.0;
    bool stable_ = false;


    // =====================================================
    // METRIC OUTPUT STATE
    // =====================================================

    bool metric_initialized_ = false;
    Eigen::Vector3d metric_position_ = Eigen::Vector3d::Zero();

    std::ofstream csv_;
};


// =========================================================
// MAIN
// =========================================================

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AlignedScaleOdom>());
    rclcpp::shutdown();
    return 0;
}
