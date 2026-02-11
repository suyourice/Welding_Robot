#include <tum_ics_ur10_controller_tutorial/operational_space_controller_6dof_spline_following.h>
#include <tum_ics_ur_robot_msgs/ControlData.h>
#include <Eigen/SVD>
#include <Eigen/Geometry>

namespace tum_ics_ur_robot_lli
{
  namespace RobotControllers
  {

    // =========================================================================
    //  Constructor
    // =========================================================================
    OperationalSpaceController6DOFSplineFollowing::OperationalSpaceController6DOFSplineFollowing(
        double weight, const QString &name)
        : ControlEffort(name, SPLINE_TYPE, JOINT_SPACE, weight),
          is_first_iter_(true),
          current_state_(State::INIT),
          controller_type_(ControllerType::PD),
          control_space_(ControlSpace::JOINT),
          model_("ur10_model"),
          path_spline_valid_(false),
          path_desired_velocity_(0.05)
    {
      // UR10 DH parameters
      d1_ = 0.1273;
      a2_ = -0.612;
      a3_ = -0.5723;
      d4_ = 0.163941;
      d5_ = 0.1157;
      d6_ = 0.0922;

      // Gain matrices
      Kp_PD_ = 20.0 * Matrix3d::Identity();
      Kd_PD_ = 20.0 * Matrix3d::Identity();
      Kreg_PD_ = Matrix6d::Zero();
      Kreg_PD_.block<3, 3>(0, 0) = 20.0 * Matrix3d::Identity();
      Kreg_PD_.block<3, 3>(3, 3) = 1.0 * Matrix3d::Identity();

      Kp_PID_ = 5.0 * Matrix3d::Identity();
      Kd_PID_ = 5.0 * Matrix3d::Identity();
      Ki_PID_ = 5.0 * Matrix3d::Identity();

      // Time parameters
      t_INIT_ = 10.0;
      t_LINEAR_ = 10.0;

      // Safe non-singular pose: 0, -90, -90, -90, 90, 0
      non_singular_pose_ << 0, -M_PI / 2, -M_PI / 2, -M_PI / 2, M_PI / 2, 0;

      // Adaptive
      theta_.setZero();
      ro_.setConstant(0.1);

      // Errors
      integral_error_acc_.setZero();

      // State variables
      q_.setZero();
      X_.setZero();
      last_q_.setZero();
      last_X_.setZero();
      path_first_waypoint_.setZero();

      // ROS Publishers
      joint_states_des_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("/joint_states_des", 10);
      lyapunov_pub_ = nh_.advertise<std_msgs::Float32>("/lyapunov", 10);
      steady_state_error_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("/steady_state_error", 10);
      cartesian_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("/cart_coor", 10);
      control_data_pub_ = nh_.advertise<tum_ics_ur_robot_msgs::ControlData>(
          "operational_space_controller_data", 1);
      admittance_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("/admittance_state", 10);

      // Trajectory RViz publishers
      traj_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/desired_trajectory_pose", 10);
      traj_path_pub_ = nh_.advertise<nav_msgs::Path>("/desired_trajectory_path", 1, true);
      traj_path_msg_.header.frame_id = "world";
      traj_max_points_ = 5000;

      // Admittance
      admittance_filter_ = std::make_unique<AdmittanceFilter>(nh_, "/schunk_netbox/raw");
      use_admittance_ = false;

      // Path subscriber
      path_sub_ = nh_.subscribe("/desired_path", 1,
                                &OperationalSpaceController6DOFSplineFollowing::pathCallback, this);
    }

    OperationalSpaceController6DOFSplineFollowing::~OperationalSpaceController6DOFSplineFollowing()
    {
    }

    // =========================================================================
    //  Setters
    // =========================================================================
    void OperationalSpaceController6DOFSplineFollowing::setQInit(const JointState &q_init)
    {
      q_init_ = q_init;
    }
    void OperationalSpaceController6DOFSplineFollowing::setQHome(const JointState &q_home)
    {
      q_home_ = q_home;
    }
    void OperationalSpaceController6DOFSplineFollowing::setQPark(const JointState &q_park)
    {
      q_park_ = q_park;
    }

    // =========================================================================
    //  Path callback – build cubic spline from nav_msgs/Path
    // =========================================================================
    void OperationalSpaceController6DOFSplineFollowing::pathCallback(
        const nav_msgs::Path::ConstPtr &msg)
    {
      const auto &poses = msg->poses;
      if (poses.size() < 3)
      {
        ROS_WARN_STREAM("[SplineFollow] Path has < 3 waypoints (" << poses.size()
                        << "), ignoring.");
        return;
      }

      // -----------------------------------------------------------------
      //  1.  Collect real waypoints & compute cumulative arc-length -> time
      // -----------------------------------------------------------------
      std::vector<cc::Scalar> segments;
      std::vector<cc::LinearPosition> samples;

      segments.push_back(0.0);
      samples.push_back(cc::LinearPosition(
          poses[0].pose.position.x,
          poses[0].pose.position.y,
          poses[0].pose.position.z));

      double arc = 0.0;
      for (size_t i = 1; i < poses.size(); ++i)
      {
        double dx = poses[i].pose.position.x - poses[i - 1].pose.position.x;
        double dy = poses[i].pose.position.y - poses[i - 1].pose.position.y;
        double dz = poses[i].pose.position.z - poses[i - 1].pose.position.z;
        arc += std::sqrt(dx * dx + dy * dy + dz * dz);

        segments.push_back(arc / path_desired_velocity_);
        samples.push_back(cc::LinearPosition(
            poses[i].pose.position.x,
            poses[i].pose.position.y,
            poses[i].pose.position.z));
      }

      if (arc < 1e-6)
      {
        ROS_WARN_STREAM("[SplineFollow] Path arc-length is ~0, ignoring.");
        return;
      }

      // -----------------------------------------------------------------
      //  2.  Insert support points for zero-vel / zero-accel boundary
      //      CubicSpline needs at least 5 entries:
      //        [real_0, SUPPORT, real_1, ..., real_N-1, SUPPORT, real_N]
      // -----------------------------------------------------------------
      // Insert support point after first real point
      double t_sup1 = segments[0] + (segments[1] - segments[0]) * 0.3;
      segments.insert(segments.begin() + 1, t_sup1);
      samples.insert(samples.begin() + 1, cc::LinearPosition::Zero()); // value ignored

      // Insert support point before last real point (index is now size()-1)
      double t_sup2 = segments.back() -
                      (segments.back() - segments[segments.size() - 2]) * 0.3;
      segments.insert(segments.end() - 1, t_sup2);
      samples.insert(samples.end() - 1, cc::LinearPosition::Zero()); // value ignored

      ROS_INFO_STREAM("[SplineFollow] Building cubic spline with "
                      << samples.size() << " knots, total arc=" << arc
                      << " m, duration=" << segments.back() << " s");

      // -----------------------------------------------------------------
      //  3.  Build spline & store
      // -----------------------------------------------------------------
      {
        std::lock_guard<std::mutex> lock(path_mtx_);
        path_spline_ = std::make_unique<SplineType>(
            control_core::CubicSpline(segments, samples));
        path_first_waypoint_ << poses[0].pose.position.x,
            poses[0].pose.position.y,
            poses[0].pose.position.z;
        path_spline_valid_ = true;
      }

      ROS_INFO_STREAM("[SplineFollow] Spline ready  t=[" << path_spline_->startTime()
                      << ", " << path_spline_->endTime() << "]  first_wp="
                      << path_first_waypoint_.transpose());
    }

    // =========================================================================
    //  init / start / stop
    // =========================================================================
    bool OperationalSpaceController6DOFSplineFollowing::init()
    {
      ROS_WARN_STREAM("OperationalSpaceController6DOFSplineFollowing::init");

      if (!model_.initRequest(nh_))
      {
        ROS_ERROR_STREAM("Error: initializing ur_model failed!");
        return false;
      }
      ROS_INFO_STREAM("ur_model initialized successfully");

      std::string ns = "~operational_space_ctrl";

      if (ros::param::has(ns))
      {
        std::vector<double> vec;
        if (ros::param::get(ns + "/gains_p_cart", vec) && vec.size() >= 3)
          for (int i = 0; i < 3; i++)
            Kp_PD_(i, i) = vec[i];
        if (ros::param::get(ns + "/gains_d_cart", vec) && vec.size() >= 3)
          for (int i = 0; i < 3; i++)
            Kd_PD_(i, i) = vec[i];
        if (ros::param::get(ns + "/gains_reg", vec) && vec.size() >= 6)
          for (int i = 0; i < 6; i++)
            Kreg_PD_(i, i) = vec[i];
        ros::param::get(ns + "/t_init", t_INIT_);
        ros::param::get(ns + "/t_linear", t_LINEAR_);
      }

      // Path following speed
      ros::param::get(ns + "/path_velocity", path_desired_velocity_);

      ROS_WARN_STREAM("Kp_PD:\n" << Kp_PD_);
      ROS_WARN_STREAM("Kd_PD:\n" << Kd_PD_);
      ROS_WARN_STREAM("Kreg_PD:\n" << Kreg_PD_);
      ROS_WARN_STREAM("Time params  INIT=" << t_INIT_ << "  LINEAR=" << t_LINEAR_);
      ROS_WARN_STREAM("Path velocity=" << path_desired_velocity_ << " m/s");

      ros::param::get(ns + "/use_admittance", use_admittance_);
      if (use_admittance_)
      {
        admittance_filter_->init("~admittance");
        ROS_WARN_STREAM("Admittance control ENABLED");
      }
      else
      {
        ROS_INFO_STREAM("Admittance control disabled");
      }

      return true;
    }

    bool OperationalSpaceController6DOFSplineFollowing::start()
    {
      ROS_WARN_STREAM("OperationalSpaceController6DOFSplineFollowing::start");
      return true;
    }

    bool OperationalSpaceController6DOFSplineFollowing::stop()
    {
      ROS_WARN_STREAM("OperationalSpaceController6DOFSplineFollowing::stop");
      return true;
    }

    // =========================================================================
    //  update  (called every control cycle)
    // =========================================================================
    Vector6d OperationalSpaceController6DOFSplineFollowing::update(
        const RobotTime &time, const JointState &state)
    {
      JointState state_adj = state;
      Vector6d offset;
      offset << 0, M_PI / 2, 0, M_PI / 2, 0, 0;
      state_adj.q += offset;

      // First iteration
      if (is_first_iter_)
      {
        q_start_ = state_adj.q;
        t0_ = time.tD();
        last_t_ = t0_;
        last_q_ = state_adj.q;
        X_ = getEndEffectorPosition(state_adj.q);
        last_X_ = X_;

        ROS_WARN_STREAM("START [RAD]:\n" << q_start_.transpose());
        ROS_WARN_STREAM("Initial EE position X_: " << X_.transpose());
        is_first_iter_ = false;
      }

      q_ = state_adj.q;
      X_ = getEndEffectorPosition(state_adj.q);

      double t_elapsed = time.tD() - t0_;
      double dt = 0.002;

      updateStateMachine(t_elapsed);

      // Singularity check
      if (control_space_ == ControlSpace::CARTESIAN)
      {
        Eigen::Matrix<double, 6, 6> J = computeJacobian(state_adj.q);
        double w = computeManipulability(J);
        if (w < 0.0)
        {
          ROS_WARN_STREAM("Near singularity! w=" << w);
          control_space_ = ControlSpace::JOINT;
          current_state_ = State::END;
        }
      }

      // Trajectory
      Vector6d q_des, qdot_des, qddot_des;
      Vector3d x_des, xdot_des, xddot_des;
      generateTrajectory(time.tD(), q_des, qdot_des, qddot_des,
                         x_des, xdot_des, xddot_des);

      // Publish desired trajectory for RViz
      if (current_state_ != State::INIT)
      {
        geometry_msgs::PoseStamped pose_msg;
        pose_msg.header.stamp = ros::Time::now();
        pose_msg.header.frame_id = traj_path_msg_.header.frame_id;
        pose_msg.pose.position.x = x_des(0);
        pose_msg.pose.position.y = x_des(1);
        pose_msg.pose.position.z = x_des(2);
        pose_msg.pose.orientation.w = 1.0;

        traj_path_msg_.header.stamp = pose_msg.header.stamp;
        traj_path_msg_.poses.push_back(pose_msg);
        if (traj_path_msg_.poses.size() > traj_max_points_)
          traj_path_msg_.poses.erase(traj_path_msg_.poses.begin());

        traj_pose_pub_.publish(pose_msg);
        traj_path_pub_.publish(traj_path_msg_);
      }

      // Control torque
      Vector6d tau;
      tau.setZero();

      if (control_space_ == ControlSpace::JOINT)
      {
        tau = jointSpaceController(state_adj, q_des, qdot_des, qddot_des, dt);
        X_ = getEndEffectorPosition(q_);
      }
      else
      {
        Vector3d xdot_current = getEndEffectorVelocity(state_adj.q, state_adj.qp);
        ROS_INFO_STREAM_THROTTLE(0.5, "[CART] x_des=" << x_des.transpose()
                                      << " X_=" << X_.transpose()
                                      << " err=" << (X_ - x_des).norm());
        tau = cartesianSpaceController(state_adj, X_, xdot_current,
                                       x_des, xdot_des, xddot_des, dt);
      }

      // Debug publish
      tum_ics_ur_robot_msgs::ControlData msg;
      msg.header.stamp = ros::Time::now();
      msg.time = time.tD();
      for (int i = 0; i < STD_DOF; i++)
      {
        msg.q[i] = state_adj.q(i);
        msg.qp[i] = state_adj.qp(i);
        msg.qpp[i] = state_adj.qpp(i);
        msg.qd[i] = q_des(i);
        msg.qpd[i] = qdot_des(i);
        msg.Dq[i] = state_adj.q(i) - q_des(i);
        msg.Dqp[i] = state_adj.qp(i) - qdot_des(i);
        msg.torques[i] = tau(i);
      }
      control_data_pub_.publish(msg);

      return tau;
    }

    // =========================================================================
    //  State machine
    // =========================================================================
    void OperationalSpaceController6DOFSplineFollowing::updateStateMachine(double t_elapsed)
    {
      State new_state = current_state_;

      switch (current_state_)
      {
      case State::INIT:
        if (t_elapsed > t_INIT_)
        {
          // Only transition to LINEAR if we have a path to follow
          if (path_spline_valid_)
          {
            new_state = State::LINEAR;
            control_space_ = ControlSpace::CARTESIAN;
          }
          else
          {
            // Stay in INIT (hold pose) until a path arrives
            ROS_WARN_STREAM_THROTTLE(2.0,
                "[SplineFollow] INIT done but no path received yet -- waiting. "
                "Publish a nav_msgs/Path on /desired_path.");
          }
          last_q_ = q_;
        }
        break;

      case State::LINEAR:
        if (t_elapsed > t_INIT_ + t_LINEAR_)
        {
          new_state = State::FOLLOW_PATH;
          control_space_ = ControlSpace::CARTESIAN;
          last_q_ = q_;
        }
        break;

      case State::FOLLOW_PATH:
      {
        // Transition to END when spline is done
        std::lock_guard<std::mutex> lock(path_mtx_);
        double offset = (t_elapsed + t0_) - last_t_;
        if (path_spline_valid_ && offset >= path_spline_->endTime())
        {
          new_state = State::END;
          control_space_ = ControlSpace::JOINT;
          last_q_ = q_;
          last_X_ = X_;
        }
        break;
      }

      case State::END:
      default:
        break;
      }

      if (new_state != current_state_)
      {
        ROS_INFO_STREAM("[SplineFollow] State transition: "
                        << static_cast<int>(current_state_) << " -> "
                        << static_cast<int>(new_state));
        current_state_ = new_state;
        last_t_ = t_elapsed + t0_;
        last_X_ = X_;
      }
    }

    // =========================================================================
    //  Trajectory generation
    // =========================================================================
    void OperationalSpaceController6DOFSplineFollowing::generateTrajectory(
        double t,
        Vector6d &q_des, Vector6d &qdot_des, Vector6d &qddot_des,
        Vector3d &x_des, Vector3d &xdot_des, Vector3d &xddot_des)
    {
      q_des.setZero();
      qdot_des.setZero();
      qddot_des.setZero();
      x_des.setZero();
      xdot_des.setZero();
      xddot_des.setZero();

      double offset = t - last_t_;

      ROS_INFO_STREAM_THROTTLE(0.5, "[TRAJ] State=" << static_cast<int>(current_state_)
                                    << " offset=" << offset
                                    << " last_X_=" << last_X_.transpose());

      switch (current_state_)
      {
      // -------------------------------------------------------------------
      case State::INIT:
      {
        // Joint-space ramp to non-singular pose
        q_des = (non_singular_pose_ / t_INIT_) * offset;
        break;
      }

      // -------------------------------------------------------------------
      case State::LINEAR:
      {
        // Linear Cartesian interpolation from last_X_ to path_first_waypoint_
        std::lock_guard<std::mutex> lock(path_mtx_);
        Vector3d target = path_spline_valid_ ? path_first_waypoint_ : last_X_;
        x_des = last_X_ + ((target - last_X_) / t_LINEAR_) * offset;
        break;
      }

      // -------------------------------------------------------------------
      case State::FOLLOW_PATH:
      {
        std::lock_guard<std::mutex> lock(path_mtx_);
        if (!path_spline_valid_)
        {
          x_des = last_X_;
          break;
        }

        // Clamp to spline time range
        double t_spline = std::max(path_spline_->startTime(),
                                   std::min(offset, path_spline_->endTime()));

        // Evaluate position
        cc::LinearPosition pos = path_spline_->evaluate(t_spline);
        x_des << pos(0), pos(1), pos(2);

        // Evaluate velocity (1st derivative)
        cc::LinearPosition vel = path_spline_->evaluateDiff(t_spline, 1);
        xdot_des << vel(0), vel(1), vel(2);

        // Evaluate acceleration (2nd derivative)
        cc::LinearPosition acc = path_spline_->evaluateDiff(t_spline, 2);
        xddot_des << acc(0), acc(1), acc(2);

        break;
      }

      // -------------------------------------------------------------------
      case State::END:
      default:
        q_des = closestEquivalentAngles(non_singular_pose_, q_);
        break;
      }
    }

    // =========================================================================
    //  Joint-space controller
    // =========================================================================
    Vector6d OperationalSpaceController6DOFSplineFollowing::jointSpaceController(
        const JointState &state,
        const Vector6d &q_des, const Vector6d &qdot_des,
        const Vector6d &qddot_des, double dt)
    {
      Vector6d delta_q = state.q - q_des;
      Vector6d qrdot = qdot_des - Kreg_PD_ * delta_q / 20.0;
      Vector6d S_q = state.qp - qrdot;
      return -Kreg_PD_ * S_q;
    }

    // =========================================================================
    //  Cartesian-space controller
    // =========================================================================
    Vector6d OperationalSpaceController6DOFSplineFollowing::cartesianSpaceController(
        const JointState &state,
        const Vector3d &x_current, const Vector3d &xdot_current,
        const Vector3d &x_des, const Vector3d &xdot_des,
        const Vector3d &xddot_des, double dt)
    {
      Vector6d tau;
      tau.setZero();
      Vector6d Yr_theta;

      // Admittance
      Vector3d x_des_modified = x_des;
      Vector3d xdot_des_modified = xdot_des;

      if (use_admittance_ && admittance_filter_)
      {
        Vector3d x_offset = admittance_filter_->update(dt);
        Vector3d xdot_offset = admittance_filter_->getVelocityOffset();
        x_des_modified = x_des + x_offset;
        xdot_des_modified = xdot_des + xdot_offset;

        std_msgs::Float32MultiArray adm_msg;
        Vector3d F_ext = admittance_filter_->getExternalForce();
        adm_msg.data = {
            static_cast<float>(x_offset(0)),
            static_cast<float>(x_offset(1)),
            static_cast<float>(x_offset(2)),
            static_cast<float>(F_ext(0)),
            static_cast<float>(F_ext(1)),
            static_cast<float>(F_ext(2))};
        admittance_pub_.publish(adm_msg);
      }

      Vector3d delta_x = x_current - x_des_modified;
      Vector3d delta_xdot = xdot_current - xdot_des_modified;
      integral_error_acc_ += delta_x * dt;

      Eigen::Matrix<double, 6, 6> J_full = computeJacobian(state.q);
      Eigen::Matrix<double, 3, 6> J_ee = J_full.block<3, 6>(0, 0);
      Eigen::MatrixXd J_pinv = pseudoInverse(J_ee);

      Eigen::Matrix<double, 6, 6> Jdot_ee_w = computeJacobianDotTranslational(state.q, state.qp);
      Eigen::Matrix<double, 3, 6> Jdot_ee_w_translation = Jdot_ee_w.block<3, 6>(0, 0);

      if (controller_type_ == ControllerType::PD)
      {
        Vector3d xrdot = xdot_des - Kp_PD_ * delta_x;
        Vector3d xrddot = xddot_des - Kp_PD_ * delta_xdot;
        Vector6d qrdot = J_pinv * xrdot;
        Vector6d qrddot = J_pinv * (xrddot - Jdot_ee_w_translation * qrdot);
        Vector6d S_q = state.qp - qrdot;
        Yr_theta = computeYr_theta(state.q, state.qp, qrdot, qrddot);
        tau = -Kreg_PD_ * S_q + Yr_theta;
      }
      else if (controller_type_ == ControllerType::PID)
      {
        Vector3d xrdot = xdot_des - Kp_PID_ * delta_x - Ki_PID_ * integral_error_acc_;
        Vector3d xrddot = xddot_des - Kp_PID_ * delta_xdot - Ki_PID_ * delta_x;
        Vector6d qrdot = J_pinv * xrdot;
        Vector6d qrddot = J_pinv * (xrddot - Jdot_ee_w_translation * qrdot);
        Vector6d S_q = state.qp - qrdot;
        Yr_theta = computeYr_theta(state.q, state.qp, qrdot, qrddot);
        tau = -Kd_PID_(0, 0) * S_q + Yr_theta;
      }

      // Debug publish
      std_msgs::Float32MultiArray delta_msg;
      delta_msg.data = {static_cast<float>(delta_x(0)),
                        static_cast<float>(delta_x(1)),
                        static_cast<float>(delta_x(2))};
      steady_state_error_pub_.publish(delta_msg);

      std_msgs::Float32MultiArray x_des_msg;
      x_des_msg.data = {static_cast<float>(x_des(0)),
                        static_cast<float>(x_des(1)),
                        static_cast<float>(x_des(2))};
      joint_states_des_pub_.publish(x_des_msg);

      std_msgs::Float32MultiArray x_msg;
      x_msg.data = {static_cast<float>(x_current(0)),
                    static_cast<float>(x_current(1)),
                    static_cast<float>(x_current(2))};
      cartesian_pub_.publish(x_msg);

      return tau;
    }

    // =========================================================================
    //  Helper functions
    // =========================================================================
    Vector6d OperationalSpaceController6DOFSplineFollowing::closestEquivalentAngles(
        const Vector6d &q_ref, const Vector6d &q_current)
    {
      Vector6d result;
      for (int i = 0; i < 6; i++)
        result(i) = q_ref(i) + 2.0 * M_PI * std::round((q_current(i) - q_ref(i)) / (2.0 * M_PI));
      return result;
    }

    Eigen::MatrixXd OperationalSpaceController6DOFSplineFollowing::pseudoInverse(
        const Eigen::MatrixXd &matrix, double tolerance)
    {
      Eigen::JacobiSVD<Eigen::MatrixXd> svd(matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);
      const auto &singularValues = svd.singularValues();
      Eigen::MatrixXd singularValuesInv(matrix.cols(), matrix.rows());
      singularValuesInv.setZero();
      for (int i = 0; i < singularValues.size(); ++i)
      {
        if (singularValues(i) > tolerance)
          singularValuesInv(i, i) = 1.0 / singularValues(i);
      }
      return svd.matrixV() * singularValuesInv * svd.matrixU().transpose();
    }

    double OperationalSpaceController6DOFSplineFollowing::computeManipulability(
        const Eigen::Matrix<double, 6, 6> &J)
    {
      Eigen::MatrixXd JJT = J * J.transpose();
      return std::sqrt(std::abs(JJT.determinant()));
    }

    // =========================================================================
    //  Kinematics  (identical to original -- delegates to ur_model)
    // =========================================================================
    Eigen::Matrix<double, 6, 6> OperationalSpaceController6DOFSplineFollowing::computeJacobian(
        const Vector6d &q)
    {
      Eigen::Matrix4d T_0_w;
      T_0_w << -1, 0, 0, 0,
          0, -1, 0, 0,
          0, 0, 1, 0,
          0, 0, 0, 1;
      Eigen::Matrix3d R_0_w = T_0_w.block<3, 3>(0, 0);
      Eigen::Matrix<double, 6, 6> Rotation_0_w;
      Rotation_0_w.setZero();
      Rotation_0_w.block<3, 3>(0, 0) = R_0_w;
      Rotation_0_w.block<3, 3>(3, 3) = R_0_w;

      Eigen::Matrix<double, 6, 6> J_ef_0 = model_.J_ef_0(q);
      return Rotation_0_w * J_ef_0;
    }

    Eigen::Matrix<double, 6, 6>
    OperationalSpaceController6DOFSplineFollowing::computeJacobianDotTranslational(
        const Vector6d &q, const Vector6d &qp)
    {
      Eigen::Matrix<double, 6, 6> Jp_ef_0 = model_.Jp_ef_0(q, qp);
      Eigen::Matrix4d T_0_w;
      T_0_w << -1, 0, 0, 0,
          0, -1, 0, 0,
          0, 0, 1, 0,
          0, 0, 0, 1;
      Eigen::Matrix3d R_0_w = T_0_w.block<3, 3>(0, 0);
      Eigen::Matrix<double, 6, 6> Rotation_0_w;
      Rotation_0_w.setZero();
      Rotation_0_w.block<3, 3>(0, 0) = R_0_w;
      Rotation_0_w.block<3, 3>(3, 3) = R_0_w;
      return Rotation_0_w * Jp_ef_0;
    }

    Vector3d OperationalSpaceController6DOFSplineFollowing::getEndEffectorPosition(
        const Vector6d &q)
    {
      Eigen::Matrix4d T_0_w;
      T_0_w << -1, 0, 0, 0,
          0, -1, 0, 0,
          0, 0, 1, 0,
          0, 0, 0, 1;
      Eigen::Matrix4d T_ef_0 = model_.T_ef_0(q).matrix();
      Eigen::Matrix4d T_ef_w = T_0_w * T_ef_0;
      return T_ef_w.block<3, 1>(0, 3);
    }

    Vector3d OperationalSpaceController6DOFSplineFollowing::getEndEffectorVelocity(
        const Vector6d &q, const Vector6d &qp)
    {
      Eigen::Matrix<double, 6, 6> J = computeJacobian(q);
      Eigen::Matrix<double, 6, 1> V_ee_w = J * qp;
      return V_ee_w.block<3, 1>(3, 0);
    }

    Vector6d OperationalSpaceController6DOFSplineFollowing::computeYr_theta(
        const Vector6d &q, const Vector6d &qdot,
        const Vector6d &qrdot, const Vector6d &qrddot)
    {
      ur::URModel::Regressor Y = model_.regressor(q, qdot, qrdot, qrddot);
      ur::URModel::Parameters th = model_.parameterInitalGuess();
      return Y * th;
    }

  } // namespace RobotControllers
} // namespace tum_ics_ur_robot_lli
