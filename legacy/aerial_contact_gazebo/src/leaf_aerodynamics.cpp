#include <chrono>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Types.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <sdf/Element.hh>

#include "aerial_contact_gazebo/aero_model.hpp"

namespace
{

constexpr const char * kPluginName = "aerial_contact::LeafAerodynamics";

[[noreturn]] void Fail(const std::string & _message)
{
  const std::string full = std::string("[") + kPluginName + "] FATAL: " + _message;
  gzerr << full << std::endl;
  throw std::runtime_error(full);
}

template<typename T>
T Required(const std::shared_ptr<const sdf::Element> & _sdf, const char * _name)
{
  if (!_sdf || !_sdf->HasElement(_name)) {
    Fail(std::string("missing required SDF element <") + _name + ">");
  }
  sdf::Errors errors;
  const T value = _sdf->Get<T>(errors, _name);
  if (!errors.empty()) {
    std::string message = std::string("invalid <") + _name + ">";
    for (const auto & error : errors) {
      message += ": " + error.Message();
    }
    Fail(message);
  }
  return value;
}

void RequireFinite(const double _value, const char * _name)
{
  if (!std::isfinite(_value)) {
    Fail(std::string("<") + _name + "> must be finite");
  }
}

}  // namespace

namespace aerial_contact
{

class LeafAerodynamics final:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemReset
{
public:
  ~LeafAerodynamics() override
  {
    if (this->csv_.is_open()) {
      this->csv_.flush();
    }
  }

  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager &) override
  {
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm)) {
      Fail("plugin must be attached to a model entity");
    }

    this->length_ = Required<double>(_sdf, "length");
    this->width_ = Required<double>(_sdf, "width");
    this->mass_ = Required<double>(_sdf, "mass");
    this->stiffness_ = Required<double>(_sdf, "stiffness");
    this->damping_ = Required<double>(_sdf, "damping");
    this->rho_ = Required<double>(_sdf, "rho");
    this->cd_ = Required<double>(_sdf, "cd");
    this->rotorRadius_ = Required<double>(_sdf, "rotor_radius");
    this->rotorArm_ = Required<double>(_sdf, "rotor_arm");
    this->rotorPlaneZ_ = Required<double>(_sdf, "rotor_plane_z");
    this->rotorCenterX_ = Required<double>(_sdf, "rotor_center_x");
    this->rotorCenterY_ = Required<double>(_sdf, "rotor_center_y");
    this->thrustTotal_ = Required<double>(_sdf, "thrust_total");
    this->radialSpread_ = Required<double>(_sdf, "radial_spread");
    const int panels = Required<int>(_sdf, "panels");
    this->airflowEnabled_ = Required<bool>(_sdf, "airflow_enabled");
    this->pulseStart_ = Required<double>(_sdf, "pulse_start");
    this->pulseDuration_ = Required<double>(_sdf, "pulse_duration");
    this->pulseTorque_ = Required<double>(_sdf, "pulse_torque");
    this->csvPath_ = Required<std::string>(_sdf, "csv_path");
    this->logPeriod_ = Required<double>(_sdf, "log_period");
    this->hingeHeight_ = Required<double>(_sdf, "hinge_height");

    RequireFinite(this->mass_, "mass");
    RequireFinite(this->stiffness_, "stiffness");
    RequireFinite(this->damping_, "damping");
    RequireFinite(this->pulseStart_, "pulse_start");
    RequireFinite(this->pulseDuration_, "pulse_duration");
    RequireFinite(this->pulseTorque_, "pulse_torque");
    RequireFinite(this->logPeriod_, "log_period");
    if (this->mass_ <= 0.0) {
      Fail("<mass> must be positive");
    }
    if (this->stiffness_ < 0.0 || this->damping_ < 0.0) {
      Fail("<stiffness> and <damping> must be nonnegative");
    }
    if (panels <= 0) {
      Fail("<panels> must be positive");
    }
    if (this->pulseStart_ < 0.0 || this->pulseDuration_ < 0.0) {
      Fail("<pulse_start> and <pulse_duration> must be nonnegative");
    }
    if (!std::isfinite(this->pulseStart_ + this->pulseDuration_)) {
      Fail("<pulse_start> + <pulse_duration> must be finite");
    }
    if (this->logPeriod_ <= 0.0) {
      Fail("<log_period> must be positive");
    }
    if (this->csvPath_.empty()) {
      Fail("<csv_path> must not be empty");
    }
    this->panels_ = static_cast<std::size_t>(panels);

    try {
      aerial_contact_gazebo::ValidateAeroParameters(this->Parameters());
    } catch (const std::exception & error) {
      Fail(std::string("invalid aerodynamic configuration: ") + error.what());
    }
    if (!(this->hingeHeight_ - this->rotorPlaneZ_ > 0.0)) {
      Fail("nominal standoff hinge_height - rotor_plane_z must be positive");
    }

    this->jointEntity_ = model.JointByName(_ecm, "hinge");
    if (this->jointEntity_ == gz::sim::kNullEntity) {
      Fail("model has no joint named 'hinge'");
    }

    if (!_ecm.Component<gz::sim::components::JointPosition>(this->jointEntity_)) {
      _ecm.CreateComponent(this->jointEntity_, gz::sim::components::JointPosition());
    }
    if (!_ecm.Component<gz::sim::components::JointVelocity>(this->jointEntity_)) {
      _ecm.CreateComponent(this->jointEntity_, gz::sim::components::JointVelocity());
    }
    if (!_ecm.Component<gz::sim::components::JointForceCmd>(this->jointEntity_)) {
      _ecm.CreateComponent(
        this->jointEntity_, gz::sim::components::JointForceCmd({0.0}));
    }

    this->OpenCsv();
    this->configured_ = true;
    gzmsg << "[" << kPluginName << "] configured for joint 'hinge'; CSV: "
          << this->csvPath_ << std::endl;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override
  {
    if (!this->configured_) {
      Fail("PreUpdate called before successful configuration");
    }
    if (_info.paused) {
      return;
    }
    if (_info.dt < std::chrono::steady_clock::duration::zero()) {
      Fail("negative physics timestep detected; reset must use Gazebo's Reset callback");
    }
    if (_info.dt == std::chrono::steady_clock::duration::zero()) {
      return;
    }

    const auto position =
      _ecm.Component<gz::sim::components::JointPosition>(this->jointEntity_);
    const auto velocity =
      _ecm.Component<gz::sim::components::JointVelocity>(this->jointEntity_);
    if (!position || !velocity || position->Data().empty() || velocity->Data().empty()) {
      if (this->stateWaitSteps_++ == 0) {
        gzwarn << "[" << kPluginName
               << "] waiting one physics iteration for hinge state components"
               << std::endl;
        return;
      }
      Fail("hinge position or velocity remained unavailable after one physics iteration");
    }
    this->stateWaitSteps_ = 0;

    // Gazebo's simTime names the end of the pending physics step. The joint
    // components here still hold the state at its beginning, so use that same
    // pre-step timestamp for pulse evaluation, force calculation, and logging.
    const double time =
      std::chrono::duration<double>(_info.simTime - _info.dt).count();
    const double theta = position->Data().front();
    const double omega = velocity->Data().front();
    RequireFinite(time, "simulation time");
    RequireFinite(theta, "hinge position");
    RequireFinite(omega, "hinge velocity");

    aerial_contact_gazebo::AeroResult aero;
    try {
      aero = aerial_contact_gazebo::ComputeAero(this->Parameters(), theta, omega);
    } catch (const std::exception & error) {
      Fail(std::string("simulation safety validity failure: ") + error.what());
    }
    if (!this->airflowEnabled_) {
      aero = {};
    }
    const double pulse = aerial_contact_gazebo::PulseTorque(
      time, this->pulseStart_, this->pulseDuration_, this->pulseTorque_);
    const double commandedTorque = aero.torque + pulse;
    if (!std::isfinite(commandedTorque)) {
      Fail("combined aero and pulse torque is non-finite");
    }

    auto force = _ecm.Component<gz::sim::components::JointForceCmd>(this->jointEntity_);
    if (!force) {
      force = _ecm.CreateComponent(
        this->jointEntity_, gz::sim::components::JointForceCmd({commandedTorque}));
      if (!force) {
        Fail("could not create JointForceCmd component");
      }
    } else {
      *force = gz::sim::components::JointForceCmd({commandedTorque});
    }

    constexpr double kTimeTolerance = 1.0e-12;
    if (time + kTimeTolerance >= this->nextLogTime_) {
      this->WriteRow(time, theta, omega, aero.torque, pulse, aero.meanAirSpeed);
      do {
        this->nextLogTime_ += this->logPeriod_;
      } while (this->nextLogTime_ <= time + kTimeTolerance);
    }
  }

  void Reset(
    const gz::sim::UpdateInfo &,
    gz::sim::EntityComponentManager &) override
  {
    this->nextLogTime_ = 0.0;
    this->rowsSinceFlush_ = 0;
    this->stateWaitSteps_ = 0;
    this->OpenCsv();
    gzmsg << "[" << kPluginName << "] reset; CSV restarted" << std::endl;
  }

private:
  aerial_contact_gazebo::AeroParameters Parameters() const
  {
    return {
      this->length_, this->width_, this->rho_, this->cd_, this->rotorRadius_,
      this->rotorArm_, this->rotorPlaneZ_, this->rotorCenterX_,
      this->thrustTotal_, this->radialSpread_, this->panels_,
      this->hingeHeight_, this->rotorCenterY_};
  }

  void OpenCsv()
  {
    if (this->csv_.is_open()) {
      this->csv_.flush();
      this->csv_.close();
    }
    this->csv_.clear();
    this->csv_.open(this->csvPath_, std::ios::out | std::ios::trunc);
    if (!this->csv_.is_open()) {
      Fail(std::string("could not open CSV output '") + this->csvPath_ + "'");
    }
    this->csv_ << "time_s,theta_rad,omega_rad_s,aero_torque_nm,pulse_torque_nm,"
                  "air_speed_m_s,standoff_m\n";
    this->csv_.flush();
    if (!this->csv_) {
      Fail(std::string("could not write CSV header to '") + this->csvPath_ + "'");
    }
  }

  void WriteRow(
    const double _time, const double _theta, const double _omega,
    const double _aeroTorque, const double _pulseTorque, const double _airSpeed)
  {
    const double standoff = this->hingeHeight_ - this->rotorPlaneZ_;
    if (!std::isfinite(_time) || !std::isfinite(_theta) || !std::isfinite(_omega) ||
      !std::isfinite(_aeroTorque) || !std::isfinite(_pulseTorque) ||
      !std::isfinite(_airSpeed) || !std::isfinite(standoff))
    {
      Fail("refusing to write non-finite CSV observation");
    }
    this->csv_ << std::setprecision(17)
               << _time << ',' << _theta << ',' << _omega << ','
               << _aeroTorque << ',' << _pulseTorque << ',' << _airSpeed << ','
               << standoff << '\n';
    if (!this->csv_) {
      Fail(std::string("failed writing CSV output '") + this->csvPath_ + "'");
    }
    if (++this->rowsSinceFlush_ >= 64) {
      this->csv_.flush();
      this->rowsSinceFlush_ = 0;
      if (!this->csv_) {
        Fail(std::string("failed flushing CSV output '") + this->csvPath_ + "'");
      }
    }
  }

  gz::sim::Entity jointEntity_{gz::sim::kNullEntity};
  std::ofstream csv_;
  std::string csvPath_;
  double length_{0.0};
  double width_{0.0};
  double mass_{0.0};
  double stiffness_{0.0};
  double damping_{0.0};
  double rho_{0.0};
  double cd_{0.0};
  double rotorRadius_{0.0};
  double rotorArm_{0.0};
  double rotorPlaneZ_{0.0};
  double rotorCenterX_{0.0};
  double rotorCenterY_{0.0};
  double thrustTotal_{0.0};
  double radialSpread_{0.0};
  std::size_t panels_{0};
  bool airflowEnabled_{false};
  double pulseStart_{0.0};
  double pulseDuration_{0.0};
  double pulseTorque_{0.0};
  double logPeriod_{0.0};
  double hingeHeight_{0.0};
  double nextLogTime_{0.0};
  std::size_t rowsSinceFlush_{0};
  std::size_t stateWaitSteps_{0};
  bool configured_{false};
};

}  // namespace aerial_contact

GZ_ADD_PLUGIN(
  aerial_contact::LeafAerodynamics,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate,
  gz::sim::ISystemReset)

GZ_ADD_PLUGIN_ALIAS(
  aerial_contact::LeafAerodynamics,
  "aerial_contact::LeafAerodynamics")
