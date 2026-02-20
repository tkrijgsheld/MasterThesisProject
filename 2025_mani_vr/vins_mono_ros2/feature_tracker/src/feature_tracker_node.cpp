#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging_macros.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <cv_bridge/cv_bridge.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <opencv2/aruco.hpp>

#include "feature_tracker.h"

#define SHOW_UNDISTORTION 0

vector<uchar> r_status;
vector<float> r_err;
queue<sensor_msgs::msg::Image::ConstPtr> img_buf;

rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_img;
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_match;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_restart;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_initpose;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_hand_eye_calib;

FeatureTracker trackerData[NUM_OF_CAM];
double first_image_time;
int pub_count = 1;
bool first_image_flag = true;
double last_image_time = 0;
bool init_pub = 0;
bool cam_pose_calibrated = false;
bool hand_eye_calibrated = false;
std::vector<int> markers_detected_per_id(9,0);

const float MARKER_ZERO_LENGTH = 0.05;
const float FINGER_MARKER_LENGTH = 0.01;

// Structure for pose using a 3d rotation vector
struct Pose
{
    cv::Vec3d rvec;
    cv::Vec3d tvec;
};

std::array<Pose, 9> poses;
std::array<bool, 9> pose_sent = {false, false, false, false, false, false, false, false, false};

/*
Inverses a pose from camera-to-marker to marker-to-camera
Note the input pose contains 3d rotation vectors, while it returns a pose with a 4d quaternion
*/ 
geometry_msgs::msg::Pose compute_reverse_transform(Pose p)
{
    cv::Vec3d rvec = p.rvec;
    cv::Vec3d tvec = p.tvec;

    cv::Mat R_cam_to_marker;
    cv::Rodrigues(rvec, R_cam_to_marker);
    cv::Mat t_cam_to_marker = (cv::Mat_<double>(3,1) << tvec[0], tvec[1], tvec[2]);

    cv::Mat R_marker_to_cam = R_cam_to_marker.t();
    cv::Mat t_marker_to_cam = -R_marker_to_cam * t_cam_to_marker;

    tf2::Matrix3x3 tf_R(
        R_marker_to_cam.at<double>(0,0), R_marker_to_cam.at<double>(0,1), R_marker_to_cam.at<double>(0,2),
        R_marker_to_cam.at<double>(1,0), R_marker_to_cam.at<double>(1,1), R_marker_to_cam.at<double>(1,2),
        R_marker_to_cam.at<double>(2,0), R_marker_to_cam.at<double>(2,1), R_marker_to_cam.at<double>(2,2)
    );

    tf2::Quaternion q;
    tf_R.getRotation(q);

    geometry_msgs::msg::Pose pose;
    pose.position.x = t_marker_to_cam.at<double>(0);
    pose.position.y = t_marker_to_cam.at<double>(1);
    pose.position.z = t_marker_to_cam.at<double>(2);
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
 
    return pose;
}

/*
Sends the pose of the camera in the frame of the marker to python
*/
void send_cam_pose(Pose pose, sensor_msgs::msg::Image::SharedPtr msg, int index)
{
    geometry_msgs::msg::PoseStamped cam_pose_msg;
    cam_pose_msg.header.stamp = msg->header.stamp;
    cam_pose_msg.pose = compute_reverse_transform(pose);
    if (SHORT_CAM_NAME == "cam0") {
        switch (index)
        {
        case 0:
            cam_pose_msg.header.frame_id = "world";
            pub_initpose->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 1:
            cam_pose_msg.header.frame_id = "first";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 2:
            cam_pose_msg.header.frame_id = "middle";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 3:
            cam_pose_msg.header.frame_id = "ring";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 4:
            cam_pose_msg.header.frame_id = "little";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        default:
            RCUTILS_LOG_WARN("Unexpected index in send_cam_poses: %d", index);
            RCUTILS_LOG_WARN("Not publishing camera pose");
            break;
        }
    } else if (SHORT_CAM_NAME == "cam1") {
        switch (index)
        {
        case 0:
            cam_pose_msg.header.frame_id = "world";
            pub_initpose->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 5:
            cam_pose_msg.header.frame_id = "first";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 6:
            cam_pose_msg.header.frame_id = "middle";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 7:
            cam_pose_msg.header.frame_id = "ring";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        case 8:
            cam_pose_msg.header.frame_id = "little";
            pub_hand_eye_calib->publish(cam_pose_msg);
            RCUTILS_LOG_INFO("Sent cam pose with frame id %s", cam_pose_msg.header.frame_id.c_str());
            break;
        default:
            RCUTILS_LOG_WARN("Unexpected index in send_cam_poses: %d", index);
            RCUTILS_LOG_WARN("Not publishing camera pose");
            break;
        }
    } else {
        RCUTILS_LOG_WARN("Unknown camera name %s, not publishing camera pose", SHORT_CAM_NAME.c_str());
    }
}

// Calibrates the camera pose using aruco markers both for the world frame pose and hand-eye calibration
cv::Mat calibrate_cam_pose(cv::Mat img, sensor_msgs::msg::Image::SharedPtr msg)
{
    cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_250);
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(img, dictionary, corners, ids);
    cv::Mat cam_mat = (cv::Mat_<double>(3,3) <<
                        F_X, 0, C_X,
                        0, F_Y, C_Y,
                        0, 0, 1);
    cv::Mat dist_coeffs = (cv::Mat_<double>(1,4) << K_ONE, K_TWO, P_ONE, P_TWO);
    bool marker_zero_changed = false;

    cv::Mat image_copy;
    img.copyTo(image_copy);
    if (!ids.empty()) 
    {
        std::vector<cv::Vec3d> rvecs, tvecs;
        if (hand_eye_calibrated)
        {
            cv::aruco::estimatePoseSingleMarkers(corners, MARKER_ZERO_LENGTH, cam_mat, dist_coeffs, rvecs, tvecs);
        }
        else 
        {
            cv::aruco::estimatePoseSingleMarkers(corners, FINGER_MARKER_LENGTH, cam_mat, dist_coeffs, rvecs, tvecs);
        }

        for (int i = 0; i < ids.size(); i++) {
            if (ids[i] > 8) {
                RCUTILS_LOG_INFO("Detected unexpected marker %d, skipping", ids[i]);
                continue;
            }
            if (markers_detected_per_id[ids[i]] > 10 && ids[i]!=0) {
                RCUTILS_LOG_INFO("Marker %d already sufficiently scanned, skipping", ids[i]);
                continue;
            }
            // Draw axis on detected marker
            if (!cam_pose_calibrated) { // Only draw during calibration for clarity
                cv::aruco::drawAxis(image_copy, cam_mat, dist_coeffs, rvecs[i], tvecs[i], 0.03);
            }

            if (ids[i] == 0 && hand_eye_calibrated) // Do this only after hand-eye calibration is done
            {
                markers_detected_per_id[0]++;
                poses[0].rvec = rvecs[i];
                poses[0].tvec = tvecs[i];
                marker_zero_changed = true;
            }
            if (ids[i]!=0 && ids[i] <= 8 && !hand_eye_calibrated)
            {
                markers_detected_per_id[ids[i]]++;
                poses[ids[i]].rvec = rvecs[i];
                poses[ids[i]].tvec = tvecs[i];
            }
        }
    }
    if (!cam_pose_calibrated) { // The below is only relevant during calibration. But I want to reuse the function to keep sending marker 0 to python
        bool fingers_done = true;
        for (int i=1; i<markers_detected_per_id.size(); i++) {
            if (markers_detected_per_id[i] > 10 && !pose_sent[i] && !hand_eye_calibrated) {
                send_cam_pose(poses[i], msg, i); // Send finger marker pose to python for hand-eye calibration
                pose_sent[i] = true;
            } 
        }
        if (SHORT_CAM_NAME == "cam0") {
            for (int i=1; i<=4; i++) {
                if (!pose_sent[i]) {
                    fingers_done = false;
                }
            }
        } else if (SHORT_CAM_NAME == "cam1") {
            for (int i=5; i<=8; i++) {
                if (!pose_sent[i]) {
                    fingers_done = false;
                }
            }
        }
        if (fingers_done) {
            hand_eye_calibrated = true;
        }
    }
    if (markers_detected_per_id[0] > 10 && hand_eye_calibrated && marker_zero_changed) 
    { // Send initial world frame pos to python after hand-eye calibration is done
        send_cam_pose(poses[0], msg, 0);
        cam_pose_calibrated = true;
    }

    return image_copy;
}

void img_callback(const sensor_msgs::msg::Image::SharedPtr img_msg)
{
    if(first_image_flag)
    {
        first_image_flag = false;
        first_image_time = img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9);
        last_image_time = img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9);
        return;
    }

    // detect unstable camera stream
    if (img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9) - last_image_time > 1.0 || img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9) < last_image_time)
    {
        RCUTILS_LOG_WARN("image discontinue! reset the feature tracker!");
        first_image_flag = true; 
        last_image_time = 0;
        pub_count = 1;
        std_msgs::msg::Bool restart_flag;
        restart_flag.data = true;
        pub_restart->publish(restart_flag);
        return;
    }

    last_image_time = img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9);
    // frequency control
    if (round(1.0 * pub_count / (img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9) - first_image_time)) <= FREQ)
    {
        PUB_THIS_FRAME = true;
        // reset the frequency control
        if (abs(1.0 * pub_count / (img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9) - first_image_time) - FREQ) < 0.01 * FREQ)
        {
            first_image_time = img_msg->header.stamp.sec+img_msg->header.stamp.nanosec*(1e-9);
            pub_count = 0;
        }
    }
    else
        PUB_THIS_FRAME = false;

    cv_bridge::CvImageConstPtr ptr;
    if (img_msg->encoding == "8UC1")
    {
        sensor_msgs::msg::Image img;
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        img.encoding = "mono8";
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
    }
    else
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);

    cv::Mat show_img = ptr->image;
    // cv::imshow("img", show_img);
    // cv::waitKey(0);
    TicToc t_r;
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        RCUTILS_LOG_DEBUG("processing camera %d", i);
        if (i != 1 || !STEREO_TRACK)
            trackerData[i].readImage(ptr->image.rowRange(ROW * i, ROW * (i + 1)), img_msg->header.stamp.sec+img_msg->header.stamp.nanosec * (1e-9));
        else
        {
            if (EQUALIZE)
            {
                cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE();
                clahe->apply(ptr->image.rowRange(ROW * i, ROW * (i + 1)), trackerData[i].cur_img);
            }
            else
                trackerData[i].cur_img = ptr->image.rowRange(ROW * i, ROW * (i + 1));
        }

#if SHOW_UNDISTORTION
        trackerData[i].showUndistortion("undistrotion_" + std::to_string(i));
#endif
    }

    for (unsigned int i = 0;; i++)
    {
        bool completed = false;
        for (int j = 0; j < NUM_OF_CAM; j++)
            if (j != 1 || !STEREO_TRACK)
                completed |= trackerData[j].updateID(i);
        if (!completed)
            break;
    }

   if (PUB_THIS_FRAME)
   {    
        if (!cam_pose_calibrated)
        { // Calibrate camera pose before continuing VINS MONO

            cv::Mat marker_img = calibrate_cam_pose(show_img, img_msg);
            cv_bridge::CvImage out_msg;
            out_msg.header = ptr->header;
            out_msg.encoding = "mono8";
            out_msg.image = marker_img;
            pub_match->publish(*out_msg.toImageMsg());
        }
        else 
        {
            calibrate_cam_pose(show_img, img_msg); // Keep sending marker 0 to python
            pub_count++;
            sensor_msgs::msg::PointCloud::SharedPtr feature_points(new sensor_msgs::msg::PointCloud);
            sensor_msgs::msg::ChannelFloat32 id_of_point;
            sensor_msgs::msg::ChannelFloat32 u_of_point;
            sensor_msgs::msg::ChannelFloat32 v_of_point;
            sensor_msgs::msg::ChannelFloat32 velocity_x_of_point;
            sensor_msgs::msg::ChannelFloat32 velocity_y_of_point;

            feature_points->header = img_msg->header;
            feature_points->header.frame_id = "world";

            vector<set<int>> hash_ids(NUM_OF_CAM);
            for (int i = 0; i < NUM_OF_CAM; i++)
            {
                auto &un_pts = trackerData[i].cur_un_pts;
                auto &cur_pts = trackerData[i].cur_pts;
                auto &ids = trackerData[i].ids;
                auto &pts_velocity = trackerData[i].pts_velocity;
                for (unsigned int j = 0; j < ids.size(); j++)
                {
                    if (trackerData[i].track_cnt[j] > 1)
                    {
                        int p_id = ids[j];
                        hash_ids[i].insert(p_id);
                        geometry_msgs::msg::Point32 p;
                        p.x = un_pts[j].x;
                        p.y = un_pts[j].y;
                        p.z = 1;

                        feature_points->points.push_back(p);
                        id_of_point.values.push_back(p_id * NUM_OF_CAM + i);
                        id_of_point.name = "id_of_point";
                        u_of_point.values.push_back(cur_pts[j].x);
                        u_of_point.name = "u_of_point";
                        v_of_point.values.push_back(cur_pts[j].y);
                        v_of_point.name = "v_of_point";
                        velocity_x_of_point.values.push_back(pts_velocity[j].x);
                        velocity_x_of_point.name = "velocity_x_of_point";
                        velocity_y_of_point.values.push_back(pts_velocity[j].y);
                        velocity_y_of_point.name = "velocity_y_of_point";
                    }
                }
            }

            feature_points->channels.push_back(id_of_point);
            feature_points->channels.push_back(u_of_point);
            feature_points->channels.push_back(v_of_point);
            feature_points->channels.push_back(velocity_x_of_point);
            feature_points->channels.push_back(velocity_y_of_point);

            RCUTILS_LOG_DEBUG("publish %f, at %f", feature_points->header.stamp.sec+feature_points->header.stamp.nanosec * (1e-9), rclcpp::Clock().now().nanoseconds()*(1e-9));
            // skip the first image; since no optical speed on frist image
            if (!init_pub)
            {
                init_pub = 1;
            }
            else
                pub_img->publish(*feature_points);

            if (SHOW_TRACK)
            {
                ptr = cv_bridge::cvtColor(ptr, sensor_msgs::image_encodings::BGR8);
                //cv::Mat stereo_img(ROW * NUM_OF_CAM, COL, CV_8UC3);
                cv::Mat stereo_img = ptr->image;

                for (int i = 0; i < NUM_OF_CAM; i++)
                {
                    cv::Mat tmp_img = stereo_img.rowRange(i * ROW, (i + 1) * ROW);
                    cv::cvtColor(show_img, tmp_img, CV_GRAY2RGB);

                    for (unsigned int j = 0; j < trackerData[i].cur_pts.size(); j++)
                    {
                        double len = std::min(1.0, 1.0 * trackerData[i].track_cnt[j] / WINDOW_SIZE);
                        cv::circle(tmp_img, trackerData[i].cur_pts[j], 2, cv::Scalar(255 * (1 - len), 0, 255 * len), 2);
                        //draw speed line
                        /*
                        Vector2d tmp_cur_un_pts (trackerData[i].cur_un_pts[j].x, trackerData[i].cur_un_pts[j].y);
                        Vector2d tmp_pts_velocity (trackerData[i].pts_velocity[j].x, trackerData[i].pts_velocity[j].y);
                        Vector3d tmp_prev_un_pts;
                        tmp_prev_un_pts.head(2) = tmp_cur_un_pts - 0.10 * tmp_pts_velocity;
                        tmp_prev_un_pts.z() = 1;
                        Vector2d tmp_prev_uv;
                        trackerData[i].m_camera->spaceToPlane(tmp_prev_un_pts, tmp_prev_uv);
                        cv::line(tmp_img, trackerData[i].cur_pts[j], cv::Point2f(tmp_prev_uv.x(), tmp_prev_uv.y()), cv::Scalar(255 , 0, 0), 1 , 8, 0);
                        */
                        //char name[10];
                        //sprintf(name, "%d", trackerData[i].ids[j]);
                        //cv::putText(tmp_img, name, trackerData[i].cur_pts[j], cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0));
                    }
                }
                //cv::imshow("vis", stereo_img);
                //cv::waitKey(5);
                pub_match->publish(*(ptr->toImageMsg()));
            }
        }
    }
    // RCUTILS_LOG_INFO("whole feature tracker processing costs: %fms", t_r.toc());
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto n = rclcpp::Node::make_shared("feature_tracker");

    readParameters(n);

    for (int i = 0; i < NUM_OF_CAM; i++)
        trackerData[i].readIntrinsicParameter(CAM_NAMES[i]);

    if(FISHEYE)
    {
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            trackerData[i].fisheye_mask = cv::imread(FISHEYE_MASK, 0);
            if(!trackerData[i].fisheye_mask.data)
            {
                RCUTILS_LOG_INFO("load mask fail");
            }
            else
                RCUTILS_LOG_INFO("load mask success");
        }
    }

    auto sub_img = n->create_subscription<sensor_msgs::msg::Image>(IMAGE_TOPIC, rclcpp::QoS(rclcpp::KeepLast(100)), img_callback);

    pub_img = n->create_publisher<sensor_msgs::msg::PointCloud>("feature", 1000);
    pub_match = n->create_publisher<sensor_msgs::msg::Image>("feature_img",1000);
    pub_restart = n->create_publisher<std_msgs::msg::Bool>("restart",1000);
    pub_initpose = n->create_publisher<geometry_msgs::msg::PoseStamped>("initial_pose", 1000);
    pub_hand_eye_calib = n->create_publisher<geometry_msgs::msg::PoseStamped>("hand_eye_pose", 1000);
    /*
    if (SHOW_TRACK)
        cv::namedWindow("vis", cv::WINDOW_NORMAL);
    */

    rclcpp::spin(n);
    return 0;
}


// new points velocity is 0, pub or not?
// track cnt > 1 pub?