// "Enchufe" (hardware interface) de ros2_control que conecta el driver de UR con la física de MuJoCo.
//
// Hereda del robot falso oficial de ros2_control (mock_components/GenericSystem), que ya simula todas las
// señales "de oficina" que declara el driver de UR (modo del robot, E/S, payload, speed scaling...).
// Esta clase solo sustituye lo que tiene física:
//   - juntas: posición, velocidad y par salen de MuJoCo; las órdenes de posición o velocidad mueven los servos
//   - tcp_fts_sensor: el sensor de fuerza/par de la brida (expresado en tool0, como el driver real)
//   - tcp_pose: pose de tool0 respecto al marco 'base' de UR (como el driver real)
//   - speed_scaling: el "deslizador de velocidad" sigue a set_speed_slider
#pragma once

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

#include "mock_components/generic_system.hpp"

namespace ur3_mujoco_hardware
{

class MujocoURSystem : public mock_components::GenericSystem
{
public:
  ~MujocoURSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class Modo { POSICION, VELOCIDAD, PAR };

  struct Junta
  {
    std::string nombre;  // nombre en ros2_control (puede llevar tf_prefix)
    int qpos = 0, dof = 0, actuador = 0;
    Modo modo = Modo::POSICION;
    double referencia = 0.0;  // posición que se le pide al servo
    double gain = 0.0, bias1 = 0.0, bias2 = 0.0;  // ganancias originales del servo (para el modo PAR)
    hardware_interface::StateInterface::SharedPtr pos, vel, par;
    hardware_interface::CommandInterface::SharedPtr cmd_pos, cmd_vel, cmd_par;
  };

  void set_modo(Junta & j, Modo modo);
  void publicar_fuerza_y_pose();

  mjModel * model_ = nullptr;
  mjData * data_ = nullptr;
  double tiempo_objetivo_ = 0.0;
  std::vector<Junta> juntas_;
  int site_base_ = -1, site_tool0_ = -1, site_ft_ = -1, sensor_fuerza_ = -1, sensor_par_ = -1;
  std::vector<hardware_interface::StateInterface::SharedPtr> ft_, pose_;
  hardware_interface::StateInterface::SharedPtr speed_scaling_;
  hardware_interface::CommandInterface::SharedPtr speed_slider_cmd_;
};

}  // namespace ur3_mujoco_hardware
