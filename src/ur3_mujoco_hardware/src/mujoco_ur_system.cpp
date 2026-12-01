#include "ur3_mujoco_hardware/mujoco_ur_system.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ur3_mujoco_hardware
{
namespace
{
// "tf_prefix" + "shoulder_pan_joint" termina en "shoulder_pan_joint": así funciona con o sin prefijo.
bool termina_en(const std::string & texto, const std::string & final)
{
  return texto.size() >= final.size() &&
         texto.compare(texto.size() - final.size(), final.size(), final) == 0;
}

int id_mujoco(const mjModel * m, mjtObj tipo, const std::string & nombre)
{
  const int id = mj_name2id(m, tipo, nombre.c_str());
  if (id < 0) {
    throw std::runtime_error("el modelo MuJoCo no tiene '" + nombre + "'");
  }
  return id;
}
}  // namespace

MujocoURSystem::~MujocoURSystem()
{
  mj_deleteData(data_);
  mj_deleteModel(model_);
}

hardware_interface::CallbackReturn MujocoURSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (GenericSystem::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto it = info_.hardware_parameters.find("mujoco_model");
  if (it == info_.hardware_parameters.end()) {
    RCLCPP_FATAL(get_logger(), "Falta el parámetro <param name=\"mujoco_model\"> (ruta al scene.xml)");
    return hardware_interface::CallbackReturn::ERROR;
  }
  char error[1000] = "";
  model_ = mj_loadXML(it->second.c_str(), nullptr, error, sizeof(error));
  if (!model_) {
    RCLCPP_FATAL(get_logger(), "No se pudo cargar %s: %s", it->second.c_str(), error);
    return hardware_interface::CallbackReturn::ERROR;
  }
  data_ = mj_makeData(model_);
  RCLCPP_INFO(
    get_logger(), "MuJoCo %s: %s (paso %.1f ms)", mj_versionString(), it->second.c_str(),
    model_->opt.timestep * 1e3);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoURSystem::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  if (GenericSystem::on_configure(previous_state) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    // Juntas: cada junta de ros2_control se empareja con la junta y el servo del mismo nombre en MuJoCo
    juntas_.clear();
    for (const auto & info : info_.joints) {
      Junta j;
      j.nombre = info.name;
      int id = -1;
      for (int i = 0; i < model_->njnt && id < 0; ++i) {
        if (termina_en(info.name, mj_id2name(model_, mjOBJ_JOINT, i))) {
          id = i;
        }
      }
      if (id < 0) {
        throw std::runtime_error("el modelo MuJoCo no tiene la junta " + info.name);
      }
      j.qpos = model_->jnt_qposadr[id];
      j.dof = model_->jnt_dofadr[id];
      j.actuador = id_mujoco(model_, mjOBJ_ACTUATOR, mj_id2name(model_, mjOBJ_JOINT, id));
      j.gain = model_->actuator_gainprm[j.actuador * mjNGAIN];
      j.bias1 = model_->actuator_biasprm[j.actuador * mjNBIAS + 1];
      j.bias2 = model_->actuator_biasprm[j.actuador * mjNBIAS + 2];
      // postura inicial: la que declara la descripción del UR (initial_positions.yaml)
      for (const auto & si : info.state_interfaces) {
        if (si.name == hardware_interface::HW_IF_POSITION && !si.initial_value.empty()) {
          data_->qpos[j.qpos] = std::stod(si.initial_value);
        }
      }
      j.referencia = data_->qpos[j.qpos];
      j.pos = get_state_interface_handle(info.name + "/" + hardware_interface::HW_IF_POSITION);
      j.vel = get_state_interface_handle(info.name + "/" + hardware_interface::HW_IF_VELOCITY);
      j.par = get_state_interface_handle(info.name + "/" + hardware_interface::HW_IF_EFFORT);
      j.cmd_pos = get_command_interface_handle(info.name + "/" + hardware_interface::HW_IF_POSITION);
      j.cmd_vel = get_command_interface_handle(info.name + "/" + hardware_interface::HW_IF_VELOCITY);
      j.cmd_par = get_command_interface_handle(info.name + "/" + hardware_interface::HW_IF_EFFORT);
      juntas_.push_back(j);
    }

    // Sensores: fuerza/par de la brida y pose del TCP
    site_base_ = id_mujoco(model_, mjOBJ_SITE, "base");
    site_tool0_ = id_mujoco(model_, mjOBJ_SITE, "tool0");
    ft_.clear();
    pose_.clear();
    for (const auto & info : info_.sensors) {
      if (termina_en(info.name, "tcp_fts_sensor")) {
        // El UR3 CB3 no tiene sensor de fuerza en la brida (y su modelo tampoco), aunque la descripción
        // de UR lo declare: entonces la interfaz se queda en 0, como en el robot real.
        if (mj_name2id(model_, mjOBJ_SENSOR, "ft_force") < 0) {
          RCLCPP_INFO(get_logger(), "El modelo no tiene sensor de fuerza/par: %s queda en 0", info.name.c_str());
          continue;
        }
        site_ft_ = id_mujoco(model_, mjOBJ_SITE, "ft_frame");
        sensor_fuerza_ = id_mujoco(model_, mjOBJ_SENSOR, "ft_force");
        sensor_par_ = id_mujoco(model_, mjOBJ_SENSOR, "ft_torque");
        for (const char * eje : {"force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"}) {
          ft_.push_back(get_state_interface_handle(info.name + "/" + eje));
        }
      } else if (termina_en(info.name, "tcp_pose")) {
        for (const char * c : {"position.x", "position.y", "position.z", "orientation.x",
                               "orientation.y", "orientation.z", "orientation.w"}) {
          pose_.push_back(get_state_interface_handle(info.name + "/" + c));
        }
      }
    }
    for (const auto & info : info_.gpios) {
      if (termina_en(info.name, "speed_scaling")) {
        speed_scaling_ = get_state_interface_handle(info.name + "/speed_scaling_factor");
        speed_slider_cmd_ = get_command_interface_handle(info.name + "/target_speed_fraction_cmd");
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "%s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  mj_forward(model_, data_);
  tiempo_objetivo_ = data_->time;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MujocoURSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  const auto r = GenericSystem::perform_command_mode_switch(start_interfaces, stop_interfaces);
  // Al cambiar de controlador (p. ej. trayectorias -> velocidad) cada junta pasa al modo nuevo
  for (const auto & nombre : start_interfaces) {
    for (auto & j : juntas_) {
      if (nombre == j.cmd_pos->get_name()) {
        set_modo(j, Modo::POSICION);
      } else if (nombre == j.cmd_vel->get_name()) {
        set_modo(j, Modo::VELOCIDAD);
      } else if (nombre == j.cmd_par->get_name()) {
        set_modo(j, Modo::PAR);
      }
    }
  }
  return r;
}

void MujocoURSystem::set_modo(Junta & j, Modo modo)
{
  j.modo = modo;
  j.referencia = data_->qpos[j.qpos];  // arranca desde donde está, sin saltos
  // En modo PAR el servo se desconecta (queda solo la compensación de gravedad del controlador del UR)
  const bool servo = modo != Modo::PAR;
  model_->actuator_gainprm[j.actuador * mjNGAIN] = servo ? j.gain : 0.0;
  model_->actuator_biasprm[j.actuador * mjNBIAS + 1] = servo ? j.bias1 : 0.0;
  model_->actuator_biasprm[j.actuador * mjNBIAS + 2] = servo ? j.bias2 : 0.0;
  data_->qfrc_applied[j.dof] = 0.0;
}

hardware_interface::return_type MujocoURSystem::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // 1. El robot falso oficial actualiza las señales sin física (modos, E/S, payload...)
  const auto r = GenericSystem::read(time, period);
  if (r != hardware_interface::return_type::OK) {
    return r;
  }

  // 2. Órdenes de los controladores -> referencia de cada servo (como servoj / speedj en el UR real)
  const double dt = period.seconds();
  for (auto & j : juntas_) {
    double cmd = std::numeric_limits<double>::quiet_NaN();
    switch (j.modo) {
      case Modo::POSICION:
        std::ignore = get_command(j.cmd_pos, cmd, true);
        if (std::isfinite(cmd)) {
          j.referencia = cmd;
        }
        break;
      case Modo::VELOCIDAD:
        std::ignore = get_command(j.cmd_vel, cmd, true);
        if (std::isfinite(cmd)) {
          j.referencia += cmd * dt;
        }
        break;
      case Modo::PAR:
        std::ignore = get_command(j.cmd_par, cmd, true);
        if (std::isfinite(cmd)) {
          const double * lim = model_->jnt_actfrcrange + 2 * model_->dof_jntid[j.dof];
          data_->qfrc_applied[j.dof] = std::clamp(cmd, lim[0], lim[1]);
        }
        break;
    }
    data_->ctrl[j.actuador] = j.referencia;
  }

  // 3. Avanzar la física exactamente lo que ha pasado desde el último ciclo (2 ms a 500 Hz)
  tiempo_objetivo_ += dt;
  while (data_->time < tiempo_objetivo_ - 0.5 * model_->opt.timestep) {
    mj_step(model_, data_);
  }

  // 4. Estado de las juntas, igual que lo publica el driver real en /joint_states
  for (auto & j : juntas_) {
    std::ignore = set_state(j.pos, data_->qpos[j.qpos], true);
    std::ignore = set_state(j.vel, data_->qvel[j.dof], true);
    std::ignore = set_state(j.par, data_->qfrc_actuator[j.dof] + data_->qfrc_applied[j.dof], true);
  }
  publicar_fuerza_y_pose();

  // 5. Deslizador de velocidad (servicio set_speed_slider) -> speed_scaling, como en la tablet
  if (speed_scaling_ && speed_slider_cmd_) {
    double fraccion = std::numeric_limits<double>::quiet_NaN();
    std::ignore = get_command(speed_slider_cmd_, fraccion, true);
    if (std::isfinite(fraccion) && fraccion >= 0.0 && fraccion <= 1.0) {
      std::ignore = set_state(speed_scaling_, fraccion, true);
    }
  }
  return hardware_interface::return_type::OK;
}

void MujocoURSystem::publicar_fuerza_y_pose()
{
  const mjtNum * r_base = data_->site_xmat + 9 * site_base_;
  const mjtNum * r_tool0 = data_->site_xmat + 9 * site_tool0_;

  if (!ft_.empty()) {
    // MuJoCo da la fuerza que la muñeca hace sobre lo que cuelga de la brida, en el marco ft_frame.
    // El UR reporta la fuerza externa sobre la herramienta (signo contrario) expresada en tool0.
    std::array<mjtNum, 6> local{};
    for (int k = 0; k < 3; ++k) {
      local[k] = -data_->sensordata[model_->sensor_adr[sensor_fuerza_] + k];
      local[3 + k] = -data_->sensordata[model_->sensor_adr[sensor_par_] + k];
    }
    const mjtNum * r_ft = data_->site_xmat + 9 * site_ft_;
    for (int v = 0; v < 2; ++v) {
      mjtNum mundo[3], en_tool0[3];
      mju_mulMatVec3(mundo, r_ft, local.data() + 3 * v);
      mju_mulMatTVec3(en_tool0, r_tool0, mundo);
      for (int k = 0; k < 3; ++k) {
        std::ignore = set_state(ft_[3 * v + k], en_tool0[k], true);
      }
    }
  }

  if (!pose_.empty()) {
    // pose de tool0 en el marco 'base' de UR (el que usa el controlador del robot)
    mjtNum dp[3], p[3], r[9], q[4];
    mju_sub3(dp, data_->site_xpos + 3 * site_tool0_, data_->site_xpos + 3 * site_base_);
    mju_mulMatTVec3(p, r_base, dp);
    mju_mulMatTMat(r, r_base, r_tool0, 3, 3, 3);
    mju_mat2Quat(q, r);  // MuJoCo: w x y z
    const std::array<double, 7> valores = {p[0], p[1], p[2], q[1], q[2], q[3], q[0]};
    for (size_t k = 0; k < valores.size(); ++k) {
      std::ignore = set_state(pose_[k], valores[k], true);
    }
  }
}

}  // namespace ur3_mujoco_hardware

PLUGINLIB_EXPORT_CLASS(ur3_mujoco_hardware::MujocoURSystem, hardware_interface::SystemInterface)
