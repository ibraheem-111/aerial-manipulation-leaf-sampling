#ifndef AERIAL_CONTACT_GAZEBO__AERO_MODEL_HPP_
#define AERIAL_CONTACT_GAZEBO__AERO_MODEL_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace aerial_contact_gazebo
{

struct AeroParameters
{
  double length;
  double width;
  double rho;
  double cd;
  double rotorRadius;
  double rotorArm;
  double rotorPlaneZ;
  double rotorCenterX;
  double thrustTotal;
  double radialSpread;
  std::size_t panels;
  double hingeHeight;
  double rotorCenterY{0.0};
};

struct AeroResult
{
  double torque{0.0};
  double meanAirSpeed{0.0};
};

inline double PulseTorque(
  const double _time, const double _start, const double _duration,
  const double _torque)
{
  return (_time >= _start && _time < _start + _duration) ? _torque : 0.0;
}

inline void RequireFinite(const double _value, const char * _name)
{
  if (!std::isfinite(_value)) {
    throw std::invalid_argument(std::string(_name) + " must be finite");
  }
}

inline void ValidateAeroParameters(const AeroParameters & _p)
{
  RequireFinite(_p.length, "length");
  RequireFinite(_p.width, "width");
  RequireFinite(_p.rho, "rho");
  RequireFinite(_p.cd, "cd");
  RequireFinite(_p.rotorRadius, "rotor_radius");
  RequireFinite(_p.rotorArm, "rotor_arm");
  RequireFinite(_p.rotorPlaneZ, "rotor_plane_z");
  RequireFinite(_p.rotorCenterX, "rotor_center_x");
  RequireFinite(_p.rotorCenterY, "rotor_center_y");
  RequireFinite(_p.thrustTotal, "thrust_total");
  RequireFinite(_p.radialSpread, "radial_spread");
  RequireFinite(_p.hingeHeight, "hinge_height");

  if (_p.length <= 0.0 || _p.width <= 0.0 || _p.rho <= 0.0 ||
    _p.rotorRadius <= 0.0 || _p.radialSpread <= 0.0)
  {
    throw std::invalid_argument(
            "length, width, rho, rotor_radius, and radial_spread must be positive");
  }
  if (_p.cd < 0.0 || _p.rotorArm < 0.0 || _p.thrustTotal < 0.0) {
    throw std::invalid_argument("cd, rotor_arm, and thrust_total must be nonnegative");
  }
  if (_p.panels == 0) {
    throw std::invalid_argument("panels must be positive");
  }
}

inline AeroResult ComputeAero(
  const AeroParameters & _p, const double _theta, const double _omega)
{
  ValidateAeroParameters(_p);
  RequireFinite(_theta, "theta");
  RequireFinite(_omega, "omega");

  constexpr double kPi = 3.141592653589793238462643383279502884;
  const double panelLength = _p.length / static_cast<double>(_p.panels);
  const double rotorThrust = _p.thrustTotal / 4.0;
  const double inducedVelocity = std::sqrt(
    rotorThrust / (2.0 * _p.rho * kPi * _p.rotorRadius * _p.rotorRadius));
  const double radialSigma = _p.radialSpread * _p.rotorRadius;
  const double sinTheta = std::sin(_theta);
  const double cosTheta = std::cos(_theta);
  const std::array<double, 2> offsets{-_p.rotorArm, _p.rotorArm};

  AeroResult result;
  for (std::size_t panel = 0; panel < _p.panels; ++panel) {
    const double s = (static_cast<double>(panel) + 0.5) * panelLength;
    const double rx = s * cosTheta;
    const double rz = -s * sinTheta;
    const double panelX = rx;
    const double panelZ = _p.hingeHeight + rz;
    const double height = panelZ - _p.rotorPlaneZ;
    if (!(height > 0.0)) {
      throw std::domain_error(
              "aerodynamic panel is at or below the rotor plane (h <= 0)");
    }

    double airflowZ = 0.0;
    for (const double offsetX : offsets) {
      for (const double offsetY : offsets) {
        const double dx = panelX - (_p.rotorCenterX + offsetX);
        const double dy = -(_p.rotorCenterY + offsetY);
        const double radialSquared = dx * dx + dy * dy;
        const double upstreamDecay =
          1.0 - height / std::sqrt(height * height + _p.rotorRadius * _p.rotorRadius);
        const double radialEnvelope =
          std::exp(-radialSquared / (2.0 * radialSigma * radialSigma));
        airflowZ -= inducedVelocity * upstreamDecay * radialEnvelope;
      }
    }

    const double velocityX = _omega * rz;
    const double velocityZ = -_omega * rx;
    const double normalFlow =
      -velocityX * sinTheta + (airflowZ - velocityZ) * cosTheta;
    result.torque +=
      -s * 0.5 * _p.rho * _p.cd * _p.width * panelLength *
      normalFlow * std::abs(normalFlow);
    result.meanAirSpeed += std::abs(airflowZ);
  }

  result.meanAirSpeed /= static_cast<double>(_p.panels);
  if (!std::isfinite(result.torque) || !std::isfinite(result.meanAirSpeed)) {
    throw std::runtime_error("aerodynamic model produced a non-finite result");
  }
  return result;
}

}  // namespace aerial_contact_gazebo

#endif  // AERIAL_CONTACT_GAZEBO__AERO_MODEL_HPP_
