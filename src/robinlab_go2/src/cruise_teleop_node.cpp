// cruise_teleop_node.cpp - CAPA ROS FINA: mando Go2 -> eventos Y/B/→/← -> CruiseController | TurnController -> /cmd_vel.
// Giro en ARCO (por defecto, arc_turns=true): con el cruise activo, las flechas giran SIN parar el avance;
// durante el giro el avance baja suavemente de cruise_vel a turn_vel según |wz|/pico, y al acabar vuelve a la recta.
// Pivote (arc_turns=false, comportamiento anterior): las flechas solo giran con el cruise parado del todo.
// Durante un giro Y se ignora. B siempre manda: para el cruise y cancela el giro.
// Toda la lógica vive en include/*.hpp (probada sin ROS). Aquí solo hay cableado.
// Nodo de un solo hilo (executor por defecto): los callbacks nunca se solapan -> sin mutex.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <unitree_go/msg/wireless_controller.hpp>

#include "button_edge.hpp"
#include "cruise_controller.hpp"
#include "go2_rc.hpp"
#include "turn_controller.hpp"

using namespace std::chrono_literals;
using go2rc::Button;
using RosTwistT    = geometry_msgs::msg::Twist;
using UnitreeWireT = unitree_go::msg::WirelessController;

// Bits de WirelessController.keys (orden Unitree): RIGHT = 13, LEFT = 15.
constexpr uint32_t kKeyRight = 1u << 13;
constexpr uint32_t kKeyLeft  = 1u << 15;

class CruiseTeleop : public rclcpp::Node
{
public:
	CruiseTeleop() : Node("cruise_teleop_node")
	{
		const auto wireless_topic = declare_parameter<std::string>("wireless_topic", "/wirelesscontroller");
		const auto cmd_topic      = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
		rate_hz_       = declare_parameter<double>("publish_rate_hz", 20.0);
		ignore_chords_ = declare_parameter<bool>("ignore_when_triggers", true);
		debug_         = declare_parameter<bool>("debug", true);

		tele::CruiseParams cp;
		cp.vel        = declare_parameter<double>("cruise_vel", 0.55);
		cp.ramp.accel = declare_parameter<double>("ramp_accel", 0.3);
		cp.ramp.decel = declare_parameter<double>("ramp_decel", 0.3);
		cp.zero_tail  = declare_parameter<int>("zero_tail_ticks", 5);
		ctrl_ = tele::CruiseController(cp);

		tele::TurnParams tp;
		tp.rate      = declare_parameter<double>("turn_rate", 0.45);           // rad/s, pico (~20 deg/s; <= max_wz del bridge)
		tp.accel     = declare_parameter<double>("turn_accel", 0.8);           // rad/s^2, rampa de subida
		tp.decel     = declare_parameter<double>("turn_decel", 0.8);           // rad/s^2, rampa de bajada y de B
		tp.angle     = declare_parameter<double>("turn_angle_deg", 90.0) * M_PI / 180.0;
		tp.scale     = declare_parameter<double>("turn_scale", 1.0);           // calibración: >1 si se queda corto
		tp.zero_tail = declare_parameter<int>("turn_zero_tail_ticks", 5);
		turn_ = tele::TurnController(tp);

		// ⚙ ARC TURN: girar sin parar el avance (evita pivotes puros, que castigan a FAST-LIO2)
		arc_turns_ = declare_parameter<bool>("arc_turns", true);
		turn_vel_  = declare_parameter<double>("turn_vel", 0.25);               // m/s durante el pico del giro (radio ~ turn_vel/turn_rate)
		turn_vel_  = std::min(turn_vel_, cp.vel);

		btn::EdgeParams ep;
		ep.release_ns = static_cast<int64_t>(declare_parameter<double>("release_ms", 40.0) * 1e6);
		ep.lockout_ns = static_cast<int64_t>(declare_parameter<double>("lockout_ms", 200.0) * 1e6);
		edge_a_ = btn::EdgeDetector(ep);
		edge_b_ = btn::EdgeDetector(ep);
		edge_r_ = btn::EdgeDetector(ep);
		edge_l_ = btn::EdgeDetector(ep);

		pub_ = create_publisher<RosTwistT>(cmd_topic, 10);
		sub_ = create_subscription<UnitreeWireT>(wireless_topic, rclcpp::SensorDataQoS(),
			[this](UnitreeWireT::SharedPtr m) { onWireless(m->keys); });
		feed_timer_ = create_wall_timer(10ms, [this]() { feed(last_keys_); });   // rearma si el topic es on-change
		ctrl_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz_), [this]() { control(); });
		last_ctrl_ns_ = nowNs();

		RCLCPP_INFO(get_logger(), "[P0] CRUISE ready: Y=ON B=OFF | %.2f m/s | RIGHT/LEFT = %s turn %.0f deg CW/CCW, peak %.2f rad/s, %.1f s | %s -> %s 💡 \n",
			cp.vel, arc_turns_ ? "ARC" : "PIVOT", tp.angle * 180.0 / M_PI, turn_.peak_rate(), turn_.duration(),
			wireless_topic.c_str(), cmd_topic.c_str());
		if (arc_turns_)
			RCLCPP_INFO(get_logger(), "[P0] ARC: %.2f m/s at turn peak -> radius ~%.2f m (arrows need cruise ON) 💡 \n",
				turn_vel_, turn_vel_ / std::max(turn_.peak_rate(), 1e-3));
	}

private:
	int64_t nowNs() const { return std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count(); }

	void onWireless(uint32_t keys)
	{
		const int64_t t = nowNs();
		if (got_msg_ && debug_) {
			const double gap_ms = (t - last_msg_ns_) * 1e-6;
			if (gap_ms > 100.0) RCLCPP_WARN(get_logger(), "[P4] %.0f ms gap in controller messages, a tap may be lost ⚠ \n", gap_ms);
		}
		last_keys_ = keys; last_msg_ns_ = t; got_msg_ = true;
		feed(keys);                                   // a la velocidad del mensaje: ningún tap se pierde
	}

	void feed(uint32_t keys)
	{
		if (!got_msg_) return;
		const bool chord = ignore_chords_ && (go2rc::pressed(keys, Button::L2) || go2rc::pressed(keys, Button::R2));
		const bool raw_a = go2rc::pressed(keys, Button::Y), raw_b = go2rc::pressed(keys, Button::B);
		const int64_t t = nowNs();
		const bool raw_r = (keys & kKeyRight) != 0, raw_l = (keys & kKeyLeft) != 0;
		const bool a = edge_a_.update(!chord && raw_a, t);
		const bool b = edge_b_.update(!chord && raw_b, t);
		const bool r = edge_r_.update(!chord && raw_r, t);
		const bool l = edge_l_.update(!chord && raw_l, t);

		if (debug_) {
			if (raw_a && !prev_a_ && !a) RCLCPP_WARN(get_logger(), "[P4] Y press IGNORED: %s ⚠ \n", chord ? "L2/R2 chord" : "edge detector locked");
			if (raw_b && !prev_b_ && !b) RCLCPP_WARN(get_logger(), "[P4] B press IGNORED: %s ⚠ \n", chord ? "L2/R2 chord" : "edge detector locked");
		}
		prev_a_ = raw_a; prev_b_ = raw_b;

		if (b) {                                       // B siempre gana: para cruise y giro
			if (ctrl_.enabled() || turn_.turning()) RCLCPP_INFO(get_logger(), "[P0] Machine State -> STOP 🛑 \n");
			ctrl_.handle(tele::CruiseEvent::Stop);
			turn_.cancel();
		}
		else if (turn_.active()) {                     // durante el giro no se acepta nada más (salvo B)
			if (a || r || l) RCLCPP_WARN(get_logger(), "[P4] %s IGNORED: turn in progress (B cancels it) ⚠ \n", a ? "Y" : "Arrow");
		}
		else if (a) { if (!ctrl_.enabled()) RCLCPP_INFO(get_logger(), "[P0] Machine State -> CRUISE ⚡ \n");  ctrl_.handle(tele::CruiseEvent::Start); }
		else if (r || l) {
			if (arc_turns_) {
				// ARC: solo con el cruise activo (avanzando); nunca pivota
				if (!ctrl_.enabled()) {
					RCLCPP_WARN(get_logger(), "[P4] Arrow IGNORED: arc turns need cruise ON (press Y first) ⚠ \n");
				} else if (turn_.start(r ? tele::TurnDir::CW : tele::TurnDir::CCW)) {
					RCLCPP_INFO(get_logger(), "[P0] Machine State -> ARC TURN %s %s \n", r ? "CW" : "CCW", r ? "↻" : "↺");
				}
			} else {
				// PIVOT (comportamiento anterior): solo con el cruise parado del todo
				if (ctrl_.enabled() || cruise_busy_) {
					RCLCPP_WARN(get_logger(), "[P4] Arrow IGNORED: cruise active or still ramping down (press B and wait) ⚠ \n");
				} else if (turn_.start(r ? tele::TurnDir::CW : tele::TurnDir::CCW)) {
					RCLCPP_INFO(get_logger(), "[P0] Machine State -> TURN %s %s \n", r ? "CW" : "CCW", r ? "↻" : "↺");
				}
			}
		}
	}

	void control()
	{
		const int64_t t = nowNs();
		const double dt = std::clamp((t - last_ctrl_ns_) * 1e-9, 0.0, 0.2);   // dt medido, acotado
		last_ctrl_ns_ = t;
		const auto out = ctrl_.update(dt);
		cruise_busy_ = out.publish;                    // true mientras el cruise rampa o manda su cola de ceros

		if (turn_.active()) {
			const bool was_turning = turn_.turning();
			const auto to = turn_.update(dt);
			if (was_turning && !turn_.turning()) RCLCPP_INFO(get_logger(), "[P0] Machine State -> TURN DONE ✅ \n");

			RosTwistT m;
			m.angular.z = to.wz;
			if (arc_turns_) {
				// ARC: el avance baja de la velocidad del cruise a turn_vel según |wz|/pico.
				// wz ya viene con rampa, así que el avance también cambia de forma suave.
				const double k = std::clamp(std::abs(to.wz) / std::max(turn_.peak_rate(), 1e-3), 0.0, 1.0);
				const double vx_turn = std::min(out.vx, turn_vel_);
				m.linear.x = out.vx - (out.vx - vx_turn) * k;
				if (!to.publish && !out.publish) return;
			} else {
				if (!to.publish) return;               // PIVOT: solo giro
			}
			pub_->publish(m);
			return;
		}
		if (!out.publish) return;
		RosTwistT m; m.linear.x = out.vx;
		pub_->publish(m);
	}

	double rate_hz_, turn_vel_;
	bool ignore_chords_, debug_, arc_turns_, got_msg_ = false, prev_a_ = false, prev_b_ = false, cruise_busy_ = false;
	uint32_t last_keys_ = 0;
	int64_t last_msg_ns_ = 0, last_ctrl_ns_ = 0;
	btn::EdgeDetector edge_a_, edge_b_, edge_r_, edge_l_;
	tele::CruiseController ctrl_;
	tele::TurnController turn_;
	rclcpp::Publisher<RosTwistT>::SharedPtr pub_;
	rclcpp::Subscription<UnitreeWireT>::SharedPtr sub_;
	rclcpp::TimerBase::SharedPtr feed_timer_, ctrl_timer_;
};

int main(int argc, char** argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<CruiseTeleop>());
	rclcpp::shutdown();
	return 0;
}
