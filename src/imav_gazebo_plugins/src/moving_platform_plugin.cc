// Aciona a plataforma de pouso movel da IMAV 2026.
//
// As duas juntas (prismatica "slide" e revoluta "pitch") sao levadas a um alvo
// de posicao pelo JointController do Gazebo, ou seja, por PID e torque de
// verdade — nao por teleporte de pose. Isso importa: o prato precisa empurrar
// o drone pelo contato para que o pouso de precisao seja um teste honesto.
//
// Modos (Rulebook V3, p.14):
//   0  horizontal, parada
//   1  horizontal, transladando a <speed>
//   2  transladando a <speed> com pitch de +-<pitch_amplitude>
//
// A translacao e uma onda triangular, de modo que a velocidade e constante e
// igual a <speed> em todo o curso, como manda o rulebook (uma senoide so
// atingiria essa velocidade no meio do percurso).

#include <cmath>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/PID.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class MovingPlatformPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) override
  {
    this->model = _model;

    auto num = [&](const std::string &_n, double _d) {
      return _sdf->HasElement(_n) ? _sdf->Get<double>(_n) : _d;
    };
    auto str = [&](const std::string &_n, const std::string &_d) {
      return _sdf->HasElement(_n) ? _sdf->Get<std::string>(_n) : _d;
    };

    this->mode = static_cast<int>(num("mode", 2));
    this->stroke = num("stroke", 1.0);
    this->speed = num("speed", 0.1);
    this->pitchAmp = num("pitch_amplitude", 15.0 * M_PI / 180.0);
    this->pitchPeriod = num("pitch_period", 8.0);

    const std::string slideName = str("slide_joint", "slide");
    const std::string pitchName = str("pitch_joint", "pitch");
    this->slide = _model->GetJoint(slideName);
    this->pitch = _model->GetJoint(pitchName);

    if (!this->slide || !this->pitch)
    {
      gzerr << "[moving_platform] juntas nao encontradas: '" << slideName
            << "' / '" << pitchName << "' — plugin desativado\n";
      return;
    }

    auto ctrl = _model->GetJointController();
    // (p, i, d, imax, imin, cmdMax, cmdMin)
    ctrl->SetPositionPID(
        this->slide->GetScopedName(),
        common::PID(num("slide_p", 900.0), num("slide_i", 5.0),
                    num("slide_d", 180.0), 40.0, -40.0, 800.0, -800.0));
    ctrl->SetPositionPID(
        this->pitch->GetScopedName(),
        common::PID(num("pitch_p", 250.0), num("pitch_i", 2.0),
                    num("pitch_d", 45.0), 20.0, -20.0, 300.0, -300.0));

    this->conn = event::Events::ConnectWorldUpdateBegin(
        std::bind(&MovingPlatformPlugin::OnUpdate, this));

    gzmsg << "[moving_platform] modo " << this->mode << ", curso "
          << this->stroke << " m a " << this->speed << " m/s, pitch +-"
          << this->pitchAmp * 180.0 / M_PI << " deg\n";
  }

private:
  void OnUpdate()
  {
    const double t = this->model->GetWorld()->SimTime().Double();
    double y = 0.0;
    double p = 0.0;

    if (this->mode >= 1 && this->speed > 0.0 && this->stroke > 0.0)
    {
      // onda triangular: <half> segundos por travessia do curso
      const double half = this->stroke / this->speed;
      const double ph = std::fmod(t, 2.0 * half);
      const double tri = (ph < half) ? (ph / half) : (2.0 - ph / half);
      y = (tri - 0.5) * this->stroke;
    }

    if (this->mode >= 2 && this->pitchPeriod > 0.0)
      p = this->pitchAmp * std::sin(2.0 * M_PI * t / this->pitchPeriod);

    auto ctrl = this->model->GetJointController();
    ctrl->SetPositionTarget(this->slide->GetScopedName(), y);
    ctrl->SetPositionTarget(this->pitch->GetScopedName(), p);
  }

  physics::ModelPtr model;
  physics::JointPtr slide;
  physics::JointPtr pitch;
  event::ConnectionPtr conn;

  int mode{2};
  double stroke{1.0};
  double speed{0.1};
  double pitchAmp{0.2618};
  double pitchPeriod{8.0};
};

GZ_REGISTER_MODEL_PLUGIN(MovingPlatformPlugin)
}  // namespace gazebo
