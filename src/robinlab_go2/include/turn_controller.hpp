// turn_controller.hpp - giro en el sitio, temporizado y suave (sin ROS, probado en test/test_turn.cpp).
//
// Perfil trapezoidal de velocidad angular, igual de suave que la rampa del cruise:
//   acelera a `accel` hasta `rate`, mantiene, y frena a `decel` hasta 0, de modo que el área
//   (el ángulo girado) es exactamente angle*scale. Si el ángulo es pequeño, el perfil es triangular.
// Cada tick publica la velocidad MEDIA del perfil en ese tick: el ángulo integrado es exacto
// aunque el periodo del timer varíe.
// B (cancel) no frena en seco: baja la velocidad con la rampa `decel`, como hace el cruise.
// Al terminar o cancelar manda `zero_tail` ticks de wz = 0 para que el bridge pare limpio.
// Convención ROS (REP-103, z hacia arriba): wz < 0 = horario (CW), wz > 0 = antihorario (CCW).
#pragma once
#include <algorithm>
#include <cmath>

namespace tele
{

struct TurnParams
{
	double rate = 0.4;                 // [rad/s]   velocidad angular máxima del giro
	double accel = 0.4;                // [rad/s^2] rampa de subida
	double decel = 0.4;                // [rad/s^2] rampa de bajada (también al cancelar con B)
	double angle = M_PI / 2.0;         // [rad]     ángulo nominal (90°)
	double scale = 1.0;                // calibración: >1 si el Go2 se queda corto
	int zero_tail = 5;                 // ticks de wz = 0 al terminar o al cancelar
};

enum class TurnDir { CW, CCW };

struct TurnOutput
{
	bool publish = false;
	double wz = 0.0;
};

class TurnController
{
public:
	TurnController() { plan(); }
	explicit TurnController(const TurnParams& p) : p_(p) { plan(); }

	bool active() const { return state_ != State::Idle; }        // girando, frenando o mandando ceros
	bool turning() const { return state_ == State::Turning || state_ == State::Stopping; }
	double duration() const { return t1_ + t2_ + t3_; }
	double peak_rate() const { return wp_; }

	// Arranca un giro; false si ya hay uno en marcha (no se encolan).
	bool start(TurnDir d)
	{
		if (active()) return false;
		sign_ = (d == TurnDir::CW) ? -1.0 : 1.0;
		t_ = 0.0;
		last_w_ = 0.0;
		state_ = State::Turning;
		return true;
	}

	// B: deja de girar frenando con la rampa de bajada.
	void cancel()
	{
		if (state_ == State::Turning) state_ = State::Stopping;
	}

	TurnOutput update(double dt)
	{
		TurnOutput o;
		dt = std::max(dt, 1e-6);
		switch (state_) {
			case State::Idle:
				return o;
			case State::Turning: {
				const double t_next = std::min(t_ + dt, duration());
				const double w = (theta(t_next) - theta(t_)) / dt;   // media del perfil en el tick
				t_ = t_next;
				if (t_ >= duration()) { state_ = State::Tail; tail_left_ = p_.zero_tail; }
				last_w_ = w;
				o.publish = true; o.wz = sign_ * w;
				return o;
			}
			case State::Stopping: {
				const double w = std::max(0.0, last_w_ - std::abs(p_.decel) * dt);
				last_w_ = w;
				if (w <= 0.0) { state_ = State::Tail; tail_left_ = p_.zero_tail; }
				o.publish = true; o.wz = sign_ * w;
				return o;
			}
			case State::Tail:
				if (tail_left_ > 0) { --tail_left_; o.publish = true; o.wz = 0.0; return o; }
				state_ = State::Idle;
				return o;
		}
		return o;
	}

private:
	enum class State { Idle, Turning, Stopping, Tail };

	// Precalcula el trapecio (o triángulo) que cubre exactamente angle*scale.
	void plan()
	{
		const double A = std::abs(p_.angle) * std::max(p_.scale, 0.0);
		const double w = std::max(std::abs(p_.rate), 1e-3);
		const double a1 = std::max(std::abs(p_.accel), 1e-3), a2 = std::max(std::abs(p_.decel), 1e-3);
		const double d_ramps = w * w / (2.0 * a1) + w * w / (2.0 * a2);
		if (d_ramps <= A) {
			wp_ = w;
			t1_ = w / a1; t3_ = w / a2; t2_ = (A - d_ramps) / w;
		} else {                                       // no llega a la velocidad máxima: triángulo
			wp_ = std::sqrt(2.0 * A * a1 * a2 / (a1 + a2));
			t1_ = wp_ / a1; t3_ = wp_ / a2; t2_ = 0.0;
		}
		a1_ = a1; a2_ = a2;
	}

	// Ángulo girado (positivo) en el instante t del perfil.
	double theta(double t) const
	{
		t = std::clamp(t, 0.0, duration());
		if (t <= t1_) return 0.5 * a1_ * t * t;
		const double th1 = 0.5 * a1_ * t1_ * t1_;
		if (t <= t1_ + t2_) return th1 + wp_ * (t - t1_);
		const double th2 = th1 + wp_ * t2_;
		const double s = t - t1_ - t2_;
		return th2 + wp_ * s - 0.5 * a2_ * s * s;
	}

	TurnParams p_;
	State state_ = State::Idle;
	double sign_ = 1.0, t_ = 0.0, last_w_ = 0.0;
	double t1_ = 0.0, t2_ = 0.0, t3_ = 0.0, wp_ = 0.0, a1_ = 1.0, a2_ = 1.0;
	int tail_left_ = 0;
};

}  // namespace tele
