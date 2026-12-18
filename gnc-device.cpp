#include <gtsam/nonlinear/GncOptimizer.h>
#include <gtsam/nonlinear/cuda/SparseLevenbergMarquardt.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Point3.h>
#include <cuda_runtime.h>
#include <iostream>
using namespace gtsam;
int main(){
  cudaDeviceProp props{};
  if(cudaGetDeviceProperties(&props,0)!=cudaSuccess) return 1;
  std::cout<<props.name<<" PCG, CPU fallback disabled\n";
  for(double weak:{0.01,1e-9}) for(auto loss:{GncLossType::TLS,GncLossType::GM}) {
    NonlinearFactorGraph graph;
    Values x;
    for(int i=0;i<5;++i){
      Point3 a(i,0,0);
      x.insert(i,Point3(i+.05,-.02,.01));
      graph.addPrior(i,a,noiseModel::Isotropic::Sigma(3,.1));
    }
    Matrix3 R=Matrix3::Identity();R(0,1)=1.;R(1,1)=weak;
    auto noise=noiseModel::Gaussian::SqrtInformation(R,false);
    graph.emplace_shared<BetweenFactor<Point3>>(0,4,Point3(3,1,0),noise);
    graph.emplace_shared<BetweenFactor<Point3>>(1,4,Point3(30,20,10),noise);
    gtsam::cuda::SparseLevenbergMarquardtParams inner;
    inner.fallbackOnUnsupported=false;
    inner.linear.backend=gtsam::cuda::LinearSolverType::Pcg;
    GncParams<decltype(inner)> params(inner);
    params.setKnownInliers({0,1,2,3,4});
    params.setLossType(loss);
    GncOptimizer<decltype(params)> gpu(graph,x,params);
    GncParams<LevenbergMarquardtParams> control;
    control.setKnownInliers({0,1,2,3,4});
    control.setLossType(loss);
    GncOptimizer<decltype(control)> cpu(graph,x,control);
    auto a=gpu.optimize(),b=cpu.optimize();
    double delta=a.localCoordinates(b).norm();
    auto dw=(gpu.getWeights()-cpu.getWeights()).norm();
    std::cout<<weak<<" "<<(loss==GncLossType::TLS?"TLS":"GM")<<" diff "<<delta<<" weight_diff "<<dw<<" weights "<<gpu.getWeights().transpose()<<std::endl;
    if(!(delta<1e-5 && dw<1e-5 && gpu.getWeights()[6]<.01 && gpu.getWeights()[5]>.95))return 2;
  }
  return cudaDeviceSynchronize()==cudaSuccess?0:3;
}
