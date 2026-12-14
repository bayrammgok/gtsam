#include <gtsam/navigation/ManifoldPreintegration.h>
#include <gtsam/base/numericalDerivative.h>
#include <iostream>
#include <iomanip>
using namespace gtsam;
using Bias = imuBias::ConstantBias;
int main() {
  std::cout << std::setprecision(10);
  std::cout << "mount,scale,max_abs_jacobian_error,attitude_rad,position_m,velocity_m_s\n";
  for(int k=0;k<5;k++){
    auto p=PreintegrationParams::MakeSharedU(9.81);
    const Vector3 arm(0.25,-0.10,0.15);
    const Rot3 mount=Rot3::RzRyRx(0.3,-0.2,0.4);
    if(k) p->body_P_sensor=Pose3((k&2)?mount:Rot3(), k>=3?arm:Vector3::Zero());
    auto integrate=[&](const Bias& bias){
      ManifoldPreintegration pim(p,bias);
      for(int j=0;j<200;j++){
        double t=j*.01;
        pim.integrateMeasurement(Vector3(.3*cos(t),.5*sin(t),9.81),
            Vector3(.3*sin(2*t),.2*cos(t),.6+.2*sin(t)),.01);
      }
      return pim;
    };
    auto direct=[&](const Bias& b){
      auto x=integrate(b);
      Vector9 y;
      y<<Rot3::Logmap(x.deltaRij()),x.deltaPij(),x.deltaVij();
      return y;
    };
    const Bias initial(Vector3(.02,-.01,.03),Vector3(.01,.02,-.01));
    auto pim=integrate(initial);
    Matrix96 H;
    pim.biasCorrectedDelta(initial,H);
    auto numerical=numericalDerivative11<Vector9,Bias>(direct,initial,1e-5);
    for(double scale: {1.,0.5,0.25,0.125}){
      const Bias b(initial.accelerometer()+scale*Vector3(.02,-.01,.015),
                   initial.gyroscope()+scale*Vector3(.004,-.003,.006));
      const Vector9 y=pim.biasCorrectedDelta(b);
      auto real=integrate(b);
      const double angle=Rot3::Logmap(real.deltaRij().between(Rot3::Expmap(y.head<3>()))).norm();
      std::cout << (k==0?"unset":k==1?"identity":k==2?"rotation":k==3?"combined":"arm")
        <<","<<scale<<","<<(numerical-H).cwiseAbs().maxCoeff()<<","<<angle<<","
        <<(real.deltaPij()-y.segment<3>(3)).norm()<<","<<(real.deltaVij()-y.tail<3>()).norm()<<"\n";
    }
  }
}
