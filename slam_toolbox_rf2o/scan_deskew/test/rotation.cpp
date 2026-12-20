#include "../src/timing.hpp"
#include <iostream>
#include <stdexcept>

void require(bool ok) {
  if (!ok) throw std::runtime_error("rotation check failed");
}

int main() {
  deskew::ScanClock clock(0.1);
  bool repaired=false;
  for (int j=0;j<10;++j)
    require(clock.duration(.094,repaired)==.094 && !repaired);
  for (double d : {0., .03, .203, std::numeric_limits<double>::quiet_NaN()})
    require(clock.duration(d,repaired)==.094 && repaired);
  deskew::Bias bias;
  std::vector<float> scene(1000,2.f);
  std::deque<deskew::Rate> still;
  for (int j=0;j<=400;j++) still.push_back({j*.005,.003});
  require(!bias.update(0,scene,still));
  require(bias.update(2,scene,still) && std::abs(bias.value-.003)<1e-9);
  std::vector<double> corrected_yaw(101);
  double max_rate;
  require(deskew::integrate(still,0,.001,corrected_yaw,max_rate,bias.value) && max_rate<1e-9);
  for (auto& sample:still) {sample.t+=2;sample.w=.1;}
  require(!bias.update(4,scene,still));
  for (auto& sample:still) {sample.t+=2;sample.w=.005;}
  scene.assign(1000,3.f);
  require(!bias.update(6,scene,still));
  require(std::abs(bias.value-.003)<1e-9);
  bias.restart_window(4.05);
  require(!bias.update(4.0,scene,still) && bias.reference.empty() && bias.learned);
  require(!bias.update(4.05,scene,still));
  for (int j=1;j<=10;j++) still.push_back({6+j*.005,.005});
  require(bias.update(6.05,scene,still) && std::abs(bias.value-.0034)<1e-9);
  constexpr int n=3240;
  const double dt=0.1/(n-1), step=359*deskew::rad/(n-1);
  for (double speed : {-180.,-90.,0.,90.,180.}) {
    std::deque<deskew::Rate> rates;
    for (int i=0;i<=20;i++) rates.push_back({0.005*i,speed*deskew::rad});
    std::vector<double> yaw(n);
    double peak;
    require(deskew::integrate(rates,0,dt,yaw,peak));
    require(std::abs(peak-std::abs(speed)*deskew::rad)<1e-8);
    require(std::abs(yaw.back()-speed*deskew::rad*0.1)<1e-8);
    auto corrected = yaw;
    rates.erase(rates.begin()+4,rates.begin()+14);
    require(!deskew::integrate(rates,0,dt,yaw,peak));
    std::vector<float> r(n,INFINITY), a(n);
    double before=0,after=0;
    int seen=0;
    // Wall x=3 m. Last array element was measured first on this S2.
    for (int i=0;i<n;i++) {
      double angle=-179*deskew::rad+i*step;
      double world=angle + speed*deskew::rad*(0.05-i*dt);
      if (std::abs(world)>deskew::rad*60) continue;
      r[i]=3/std::cos(world);
      a[i]=i+1;
      before+=std::pow(r[i]*std::cos(angle)-3,2);
      ++seen;
    }
    before=std::sqrt(before/seen);
    require(deskew::integrate({{0,0},{0.01,0}},0,dt,yaw,peak)==false);
    deskew::rebin(r,a,corrected,step,true);
    int count=0;
    for (int i=0;i<n;i++) if (std::isfinite(r[i])) {
      require(a[i]>0);
      after+=std::pow(r[i]*std::cos(-179*deskew::rad+i*step)-3,2);
      ++count;
    }
    after=std::sqrt(after/count);
    std::cout<<speed<<" deg/s: wall RMSE "<<before<<" -> "<<after<<" m\n";
    require(count>seen*0.93 && after<0.003);
  }
}
