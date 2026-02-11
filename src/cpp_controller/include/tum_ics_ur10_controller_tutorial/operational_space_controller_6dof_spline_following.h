#ifndef UR_ROBOT_LLI_OPERATIONAL_SPACE_CONTROLLER_6DOF_SPLINE_FOLLOWING_H
#define UR_ROBOT_LLI_OPERATIONAL_SPACE_CONTROLLER_6DOF_SPLINE_FOLLOWING_H

#include <tum_ics_ur_robot_lli/RobotControllers/ControlEffort.h>
#include <tum_ics_ur10_controller_tutorial/AdmittanceFilter.h>
#include <ur_model/ur_model.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Float32.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <Eigen/Dense>
#include <memory>
#include <mutex>

// control_core spline
#include <control_core/types.h>
#include <control_core/trajectory/spline_trajectory.h>
#include <control_core/trajectory/polynomial_trajectory.h>

namespace tum_ics_ur_robot_lli
{
  namespace RobotControllers
  {

    /**
     * @brief Operational Space Controller with cubic-spline path following.
     *
     * State machine:
     *   INIT          – joint-space ramp to non-singular pose
     *   LINEAR        – Cartesian linear move to the first path waypoint
     *   FOLLOW_PATH   – follow the subscribed nav_msgs/Path via cubic spline
     *   END           – hold final joint pose
     */
    class OperationalSpaceController6DOFSplineFollowing : public ControlEffort
    {
    public:
      enum class State
      {
        INIT,
        LINEAR,
        FOLLOW_PATH,
        END
      };

      enum class ControllerType
      {
        SIMPLE_BREAK,
        PD,
        PID
      };

      enum class ControlSpace
      {
        JOINT,
        CARTESIAN
      };

    private:
      // First iteration flag
      bool is_first_iter_;

      // Joint states
      Vector6d q_start_;
      JointState q_init_;
      JointState q_home_;
      JointState q_park_;

      // ROS communication
      ros::NodeHandle nh_;
      ros::Publisher control_data_pub_;
      ros::Publisher joint_states_des_pub_;
      ros::Publisher lyapunov_pub_;
      ros::Publisher steady_state_error_pub_;
      ros::Publisher cartesian_pub_;
      ros::Publisher admittance_pub_;

      // Trajectory visualisation (RViz)
      ros::Publisher traj_pose_pub_;
      ros::Publisher traj_path_pub_;
      nav_msgs::Path traj_path_msg_;
      std::size_t traj_max_points_;

      // Gain matrices
      Matrix3d Kp_PD_;
      Matrix3d Kd_PD_;
      Matrix6d Kreg_PD_;

      Matrix3d Kp_PID_;
      Matrix3d Kd_PID_;
      Matrix3d Ki_PID_;

      // State machine
      State current_state_;
      ControllerType controller_type_;
      ControlSpace control_space_;

      // Time parameters
      double t_INIT_;
      double t_LINEAR_;
      double t0_;
      double last_t_;

      // State variables
      Vector6d q_;
      Vector3d X_;
      Vector6d last_q_;
      Vector3d last_X_;

      // Trajectory parameters
      Vector6d non_singular_pose_;

      // Adaptive control parameters
      Eigen::Matrix<double, 14, 1> theta_;
      Eigen::Matrix<double, 14, 1> ro_;

      // Error accumulators
      Vector3d integral_error_acc_;

      // UR10 DH parameters
      double d1_, a2_, a3_, d4_, d5_, d6_;

      ur::URModel model_;

      // Admittance
      std::unique_ptr<AdmittanceFilter> admittance_filter_;
      bool use_admittance_;

      // =====================================================================
      //  Spline path following
      // =====================================================================
      using SplineType = control_core::PolynomialTrajectory<cc::LinearPosition, cc::Scalar>;

      ros::Subscriber path_sub_;
      std::mutex path_mtx_;          ///< protects spline data
      bool path_spline_valid_;       ///< true once a valid spline is built
      std::unique_ptr<SplineType> path_spline_;  ///< cubic spline through waypoints
      double path_desired_velocity_; ///< constant traverse speed (m/s)
      Vector3d path_first_waypoint_; ///< first waypoint (target for LINEAR)

      void pathCallback(const nav_msgs::Path::ConstPtr& msg);

    public:
      OperationalSpaceController6DOFSplineFollowing(
          double weight = 1.0,
          const QString &name = "OpSpaceCtrl6DOFSpline");

      ~OperationalSpaceController6DOFSplineFollowing();

      void setQInit(const JointState &q_init);
      void setQHome(const JointState &q_home);
      void setQPark(const JointState &q_park);

    private:
      bool init() override;
      bool start() override;
      Vector6d update(const RobotTime &time, const JointState &state) override;
      bool stop() override;

      void updateStateMachine(double t_elapsed);

      void generateTrajectory(double t,
                              Vector6d &q_des, Vector6d &qdot_des, Vector6d &qddot_des,
                              Vector3d &x_des, Vector3d &xdot_des, Vector3d &xddot_des);

      Vector6d jointSpaceController(const JointState &state,
                                    const Vector6d &q_des,
                                    const Vector6d &qdot_des,
                                    const Vector6d &qddot_des,
                                    double dt);

      Vector6d cartesianSpaceController(const JointState &state,
                                         const Vector3d &x_current,
                                         const Vector3d &xdot_current,
                                         const Vector3d &x_des,
                                         const Vector3d &xdot_des,
                                         const Vector3d &xddot_des,
                                         double dt);

      Vector6d closestEquivalentAngles(const Vector6d &q_ref, const Vector6d &q_current);
      Eigen::MatrixXd pseudoInverse(const Eigen::MatrixXd &matrix, double tolerance = 1e-6);
      double computeManipulability(const Eigen::Matrix<double, 6, 6> &J);

      Eigen::Matrix<double, 6, 6> computeJacobian(const Vector6d &q);
      Eigen::Matrix<double, 6, 6> computeJacobianDotTranslational(const Vector6d &q, const Vector6d &qp);
      Vector6d computeYr_theta(const Vector6d &q, const Vector6d &qdot,
                               const Vector6d &qrdot, const Vector6d &qrddot);

      Vector3d getEndEffectorPosition(const Vector6d &q);
      Vector3d getEndEffectorVelocity(const Vector6d &q, const Vector6d &qp);
    };

  } // namespace RobotControllers
} // namespace tum_ics_ur_robot_lli

#endif // UR_ROBOT_LLI_OPERATIONAL_SPACE_CONTROLLER_6DOF_SPLINE_FOLLOWING_H
