#include <gtsam/navigation/GalileanImuFactor.h>
#include <gtsam/navigation/ManifoldPreintegration.h>
#include <chrono>
#include <future>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace gtsam;
using Clock = std::chrono::steady_clock;
struct Input { Vector3 acceleration, rate; double dt; };
constexpr int windows = 128;
int sizePerWindow = 8192;
double ms(Clock::time_point t) {
  return std::chrono::duration<double,std::milli>(Clock::now()-t).count();
}
template<class Backend>
void run(const char* name,const std::vector<Input>& data,int rep){
  using P = PreintegratedImuMeasurementsT<Backend>;
  using Factor = ImuFactorT<P>;
  auto params=PreintegrationParams::MakeSharedU(9.81);
  params->body_P_sensor=Pose3(Rot3::RzRyRx(.3,-.2,.4),Vector3(.25,-.1,.15));
  params->accelerometerCovariance=Vector3(.0001,.0002,.0003).asDiagonal();
  params->gyroscopeCovariance=Vector3(.000001,.000002,.000003).asDiagonal();
  params->integrationCovariance=1e-6*Matrix3::Identity();
  const imuBias::ConstantBias bias(Vector3(.02,-.01,.03),Vector3(.01,.02,-.01));
  auto integrate=[&](int start,int length){
    P pim(params,bias);
    for(int j=start;j<start+length;++j){
      const auto& x=data[j];
      pim.integrateMeasurement(x.acceleration,x.rate,x.dt);
    }
    return pim;
  };
  auto combine=[](const P& a,const P& b,const P& c,const P& d){
    return Factor::Merge(Factor::Merge(a,b),Factor::Merge(c,d));
  };
  double serial=0,parallel=0,cache=0,pos=0,vel=0,rot=0,cov=0,jac=0;
  for(int i=0;i<windows;i++){
    const int begin=i*sizePerWindow, n=sizePerWindow/4;
    P full(params,bias), merged(params,bias);
    auto sequential=[&](){
      auto t=Clock::now();
      full=integrate(begin,sizePerWindow);
      serial+=ms(t);
    };
    auto split=[&](){
      auto t=Clock::now();
      auto a=std::async(std::launch::async,integrate,begin,n);
      auto b=std::async(std::launch::async,integrate,begin+n,n);
      auto c=std::async(std::launch::async,integrate,begin+2*n,n);
      auto d=integrate(begin+3*n,n);
      auto x=a.get(), y=b.get(), z=c.get();
      auto tick=Clock::now();
      merged=combine(x,y,z,d);
      parallel+=ms(t);
      cache+=ms(tick);
    };
    if((i+rep)%2){split();sequential();} else {sequential();split();}
    Matrix96 J0,J1;
    full.biasCorrectedDelta(bias,J0);
    merged.biasCorrectedDelta(bias,J1);
    auto maximum=[](double& value,double sample){
      if(!std::isfinite(sample)) throw std::runtime_error("nonfinite");
      value=std::max(value,sample);
    };
    maximum(pos,(full.deltaPij()-merged.deltaPij()).norm());
    maximum(vel,(full.deltaVij()-merged.deltaVij()).norm());
    maximum(rot,Rot3::Logmap(full.deltaRij().between(merged.deltaRij())).norm());
    maximum(cov,(full.preintMeasCov()-merged.preintMeasCov()).norm()/full.preintMeasCov().norm());
    maximum(jac,(J0-J1).norm()/J0.norm());
  }
  std::cout<<name<<","<<rep<<","<<serial<<","<<parallel<<","<<cache<<","<<pos<<","<<vel<<","<<rot<<","<<cov<<","<<jac<<std::endl;
}
int main(int argc,char** argv){
  if(argc==2) sizePerWindow=std::stoi(argv[1]);
  if(sizePerWindow<4 || sizePerWindow>8192 || sizePerWindow%4) return 2;
  std::vector<Input> data;
  data.reserve(windows*sizePerWindow);
  for(int i=0;i<windows*sizePerWindow;i++){
    double t=i*.001;
    data.push_back({Vector3(.3*cos(t),.5*sin(t),9.81+.1*cos(3*t)),
      Vector3(.3*sin(2*t),.2*cos(t),.6+.2*sin(t)),.001+.00001*(i%3-1)});
  }
  std::cout<<std::setprecision(10)<<"backend,repeat,serial_ms,parallel_ms,merge_only_ms,max_position_m,max_velocity_m_s,max_angle_rad,max_covariance_rel_F,max_bias_J_rel_F\n";
  for(int i=0;i<5;i++){
    run<ManifoldPreintegration>("Manifold",data,i);
    run<LieGroupPreintegration>("LieGroup",data,i);
    run<GalileanPreintegration>("Galilean",data,i);
  }
}
