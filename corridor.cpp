#include <gtsam/nonlinear/GncOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose2.h>
#include <chrono>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <random>
#ifdef TRY_GPU
#include <gtsam/nonlinear/cuda/SparseLevenbergMarquardt.h>
#endif
using namespace gtsam;
using Params=GncParams<LevenbergMarquardtParams>;
using Opt=GncOptimizer<Params>;
using Clock=std::chrono::steady_clock;

void track(int seed, double weak, double offset) {
  NonlinearFactorGraph graph;
  Values x;
  std::mt19937 rng(seed);
  std::normal_distribution<double> normal;
  const auto odom=noiseModel::Diagonal::Sigmas(Vector3(.045,.045,.003));
  graph.addPrior(0,Pose2(),noiseModel::Isotropic::Sigma(3,0.001));
  Pose2 truth,est;
  x.insert(0,est);
  Params::IndexVector trusted{0};
  // A synthetic inspection lap around a rectangular dock, 80 m total.
  for(int i=1;i<=84;++i) {
    bool turn=i%21==0;
    Pose2 step(turn ? 0.:1.,0,turn ? M_PI_2:0.);
    truth=truth.compose(step);
    double dx=.045*normal(rng),dy=.045*normal(rng),dt=.003*normal(rng);
    Pose2 read(step.x()+dx,dy,step.theta()+dt);
    est=est.compose(read);
    x.insert(i,est);
    graph.emplace_shared<BetweenFactor<Pose2>>(i-1,i,read,odom);
    trusted.push_back(i);
  }
  Matrix3 R=Matrix3::Zero();
  R(0,0)=R(0,1)=1.; R(1,1)=weak; R(2,2)=50.;
  graph.emplace_shared<BetweenFactor<Pose2>>(0,84,Pose2(offset,-offset,0),
      noiseModel::Gaussian::SqrtInformation(R,false));
  Params p;
  p.setKnownInliers(trusted);
  Opt gnc(graph,x,p);
  const auto out=gnc.optimize();
  auto reference=LevenbergMarquardtOptimizer(graph,x).optimize();
  auto last=out.at<Pose2>(84), ref=reference.at<Pose2>(84);
  std::cout<<seed<<","<<weak<<","<<offset<<","<<(last.translation()-truth.translation()).norm()
    <<","<<(ref.translation()-truth.translation()).norm()<<","<<(last.translation()-ref.translation()).norm()
    <<","<<gnc.getWeights().tail(1)[0]<<","<<last.x()<<","<<last.y()<<"\n";
}
void bench(int type) {
  NonlinearFactorGraph graph;
  Values x;
  Matrix3 R=Matrix3::Identity(); R(0,1)=0.25;
  auto dense=noiseModel::Gaussian::SqrtInformation(R,false);
  auto diag=noiseModel::Isotropic::Sigma(3,1.);
  constexpr size_t N=2048;
  Vector weights(N);
  for(size_t i=0;i<N;++i) {
    x.insert(i,Pose2());
    graph.emplace_shared<BetweenFactor<Pose2>>(i,(i+1)%N,Pose2(),i%100<size_t(type)?dense:diag);
    weights[i]=(i%10+1)*.1;
  }
  Opt gnc(graph,x,Params());
  volatile double sum=0;
  for(int k=-5;k<20;++k) {
    auto start=Clock::now();
    for(int j=0;j<10;++j) {
      auto g=gnc.makeWeightedGraph(weights);
      sum+=g.size();
    }
    if(k>=0) std::cout<<type<<","<<k<<","<<std::chrono::duration<double,std::micro>(Clock::now()-start).count()/10<<"\n";
  }
}
int main(int argc,char**argv){
 std::cout<<std::setprecision(12);
 if(argc>1){bench(std::stoi(argv[1]));return 0;}
 std::cout<<"seed,weak,offset,gnc_m,lm_m,delta_m,weight,x,y\n";
 for(double w:{1.,.01,1e-7,1e-9,0.})
  for(double a:{0.,1.})
   for(int i=0;i<40;++i) track(i,w,a);
}
