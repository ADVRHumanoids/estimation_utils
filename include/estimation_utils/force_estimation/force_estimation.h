#ifndef ESTIMATION_UTILS_FORCE_EST_H
#define ESTIMATION_UTILS_FORCE_EST_H

#include <set>
#include <xbot2_interface/xbotinterface2.h>
#include <algorithm>
// #include <cartesian_interface/Macro.h>
#include <matlogger2/matlogger2.h>

#include <estimation_utils/utils/second_order_filter.h>

namespace estimation_utils
{

class ForceEstimation
{

public:

    typedef std::shared_ptr<ForceEstimation> Ptr;
    typedef std::weak_ptr<ForceEstimation> WeakPtr;

    static constexpr double DEFAULT_SVD_THRESHOLD = 0.05;

    /**
     * @brief ForceEstimation constructor.
     * @param model: shared pointer to ModelInterface; client code must keep this model up to date
     * with respect to the robot state
     * @param svd_threshold: threshold for solution regularization (close to singularities)
     */
    ForceEstimation(XBot::ModelInterface::ConstPtr model,
                    double rate,
                    double svd_threshold = DEFAULT_SVD_THRESHOLD);

    /**
     * @brief Constructor without rate, kept for backward compatibility. The estimator
     * works as usual, but resetOffset() and initFilter() require a rate, and throw
     * if it was not provided.
     */
    explicit ForceEstimation(XBot::ModelInterface::ConstPtr model);

    /**
    * @brief The add_link method adds one link to the list of estimated forces.
    * @param name: the name of the link
    * @param dofs: force indices to be estimated (e.g. {0,1,2} for just linear force)
    * @param chains: chain names whose joints are used for the estimation (e.g. {"left_arm"})
    * @return a shared pointer to a virtual force-torque sensor, which is updated during the
    * call to update(); use getWrench() on it to retrieve the estimated wrench.
    */
    XBot::ForceTorqueSensor::ConstPtr add_link(std::string name,
                                         std::vector<int> dofs = {},
                                         std::vector<std::string> chains = {});

    /**
     * @brief ignore measuements from the provided joints when computing
     * the force estimate
     */
    void setIgnoredJoint(const std::string& jname);

    /**
    * @brief update computes the estimation and updates all registered virtual FT-sensors
    */
    void update();

    void log(XBot::MatLogger2::Ptr logger) const;

    virtual void compute_residual(Eigen::VectorXd& res);

    bool getResiduals(Eigen::VectorXd &res) const;

    void resetOffset(double sec=3);

    bool initFilter(const double& damping = 0.8, const double& bw = 3, const double& dead_zone = 0);

protected:

    XBot::ModelInterface::ConstPtr _model;
    Eigen::VectorXd _y, _tau, _g, _b, _sol;
    double _rate;

private:

    void compute_A_b();
    void solve();

    struct TaskInfo
    {
        XBot::ForceTorqueSensor::Ptr sensor;
        std::vector<int> dofs;
        std::string link_name;
        //probably is better to store this into the forceTorque class
        Eigen::Vector6d wrench_offset;
        estimation_utils::utils::FilterWrap<Eigen::Vector6d>::Ptr filter;
    };

    std::set<int> _ignore_idx;

    Eigen::MatrixXd _Jtot;
    Eigen::MatrixXd _A;
    Eigen::MatrixXd _Jtmp;

    std::vector<TaskInfo> _tasks;
    std::set<int> _meas_idx;
    int _ndofs;

    Eigen::JacobiSVD<Eigen::MatrixXd> _svd;
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> _qr;

    //reset the offset things
    bool _reset_offset_requested = false;
    bool _reset_offset_running  = false;
    unsigned int _reset_offset_i = 0;
    double _reset_offset_N = 0;

    //filter things. For now all ft have the same filter params
    double _filter_damping;
    double _filter_bw;
    double _filter_dead_zone;
    bool _filter_in_use = false;

};

class ForceEstimationMomentumBased : public ForceEstimation
{

public:

    // CARTESIO_DECLARE_SMART_PTR(ForceEstimationMomentumBased);

    static constexpr double DEFAULT_OBS_BW = 4.0;

    ForceEstimationMomentumBased(XBot::ModelInterface::ConstPtr model,
                                 double rate,
                                 double svd_threshold = DEFAULT_SVD_THRESHOLD,
                                 double obs_bw = DEFAULT_OBS_BW);

    void compute_residual(Eigen::VectorXd& res) override;

private:


    void init_momentum_obs();

    double _k_obs;

    Eigen::VectorXd _p0, _p1, _p2, _q, _qdot, _q_old, _h, _coriolis, _y_static;
    Eigen::MatrixXd _M, _M_old, _Mdot;
};



}




#endif
