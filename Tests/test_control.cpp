// Host-side tests for SW5 control math, not a firmware build or hardware validation.
// Run: g++ -std=c++11 -O2 -Wall -Wextra -pedantic Tests/test_control.cpp -o /tmp/asa_test && /tmp/asa_test
#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <deque>
#include "../Arduino_ASA_Lab/AdaptiveControl.h"
using asa::ThermalRegulator;
using asa::HumidityRegulator;

static void thermalUnitTests(){
  ThermalRegulator c;
  c.reset(19.0f);
  assert(c.update(19,45,1,217)==217);
  assert(c.boost);
  assert(c.update(45.25f,45,1,217)==0);
  assert(c.update(48,45,1,217)==0 && c.iPWM==0);
  c.reset(44);
  c.iPWM=75; c.seedPending=false;
  c.rate=0.02f;
  int heating=c.update(44,45,1,217);
  assert(heating>0 && heating<217);
  c.rate=-0.02f;
  int cooling=c.update(44,45,1,217);
  assert(cooling>heating);
  c.retarget();
  assert(c.iPWM==0 && c.rate<0 && c.previous==44);
  assert(c.update(NAN,45,1,217)==0);
  assert(c.update(25,45,0,217)==0);
  for(int t=200;t<500;++t){
    int p=c.update(t/10.f,45,1,217);
    assert(p>=0 && p<=217);
  }
}
static void humidityUnitTests(){
  HumidityRegulator h;
  assert(!h.temperatureReady(42,45));
  assert(h.temperatureReady(43.5f,45));
  assert(h.temperatureReady(42,45)); // hysteresis
  assert(!h.temperatureReady(41,45));
  assert(h.temperatureReady(45,45));
  assert(h.pulseMs(75,15)==20000);
  assert(h.pulseMs(75,55)==15000);
  assert(h.pulseMs(75,66)==8000);
  assert(h.pulseMs(75,71)==3000);
  assert(h.pulseMs(75,72)==3000); // continue within the hysteresis band
  assert(h.pulseMs(75,73)==0);
  assert(h.pulseMs(75,72)==0); // no restart until deficit >=4
  assert(h.pulseMs(75,71)==3000);
  assert(h.pulseMs(80,80)==0);
  assert(h.pulseMs(75,NAN)==0);
  assert(HumidityRegulator::waitMs(20000)==15000);
  assert(HumidityRegulator::waitMs(15000)==15000);
  assert(HumidityRegulator::waitMs(8000)==20000);
  assert(HumidityRegulator::waitMs(3000)==30000);
  h.reset();
  assert(h.checkProgress(75,20,45));
  h.pulseEnded(20000);h.pulseEnded(20000);h.pulseEnded(20000);
  assert(!h.checkProgress(75,20,45) && h.blocked);
  assert(h.pulseMs(75,20)==0);
  h.retarget();assert(h.blocked);
  h.reset();assert(!h.blocked);
  assert(h.checkProgress(75,20,45));
  h.pulseEnded(60000);
  assert(h.checkProgress(75,25,45) && !h.blocked && h.strongOnMs==0);
  assert(!h.checkProgress(75,20,NAN));
  float p=HumidityRegulator::vaporPressure(45,20);
  assert(p>1.8f && p<2.0f);
  assert(!std::isfinite(HumidityRegulator::vaporPressure(45,NAN)));
}

struct Plant{float gain,tau,lag,ambient,target;int delay;};
static void simulatedChambers(){
  // Models are illustrative: three rounded approximations fitted to subsets
  // of the SW4 record, eight generic cases, two high lag cases and one delay stress case.
  // Fit residuals and the poorly predicted post-cutoff response prevent treating
  // these models as calibrated representations of the real chamber.
  const Plant plants[]={
    {.1993f,704,64,16.7f,45,0},{.2465f,941,63,18,45,0},{.2517f,970,62,18,45,0},
    {.20f,180,18,19,45,0},{.22f,240,40,19,45,0},{.30f,150,30,19,45,0},
    {.15f,300,15,19,45,0},{.40f,120,30,19,45,0},{.35f,200,60,19,45,0},
    {.25f,180,70,19,45,0},{.30f,240,8,19,45,0},
    {.22f,900,160,16.6f,45,0},{.22f,900,220,16.6f,45,0},
    {.22f,900,64,16.6f,45,90},
    {.22f,704,64,16.6f,25,0},{.22f,704,64,16.6f,30,0}};
  for(const Plant& p:plants){
    ThermalRegulator c;
    float ambient=p.ambient, temp=ambient, heat=0, maximum=temp, tailMin=100, tailMax=-100;
    std::deque<int> delay(p.delay+1,0);
    c.reset(temp);
    int first=-1;
    for(int t=0;t<7200;++t){
      float raw=roundf(temp*16.0f)/16.0f;
      int pwm=c.update(raw,p.target,1,217);
      assert(pwm>=0 && pwm<=217);
      delay.push_back(pwm);int applied=delay.front();delay.pop_front();
      heat+=(applied-heat)/p.lag;
      temp+=(ambient+p.gain*heat-temp)/p.tau;
      maximum=fmaxf(maximum,temp);
      if(first<0 && temp>=p.target-.5f)first=t+1;
      if(t>=6600){tailMin=fminf(tailMin,temp);tailMax=fmaxf(tailMax,temp);}
    }
    assert(first>0 && maximum<=p.target+.5f && tailMin>=p.target-.5f && tailMax<=p.target+.5f);
    std::printf("Model gain %.4f, tau %.0f s, lag %.0f s, delay %d s, target %.0f C: first target-0.5 C %d s; max %.3f C; last 10 min %.3f..%.3f C\n",
      p.gain,p.tau,p.lag,p.delay,p.target,first,maximum,tailMin,tailMax);
  }
}
static void replay(){
  // Fixed measured trajectory: hypothetical SW5 commands, NOT a forecast of
  // temperatures that would have occurred if SW5 had controlled the heater.
  std::ifstream f("Tests/thermal_replay_SW4.csv");
  assert(f.good());
  std::string line;std::getline(f,line);
  ThermalRegulator c;int n=0,prev=-1;
  bool saw44=false,saw45=false,sawCut=false;
  while(std::getline(f,line)){
    int sec,oldPWM;float t;
    assert(std::sscanf(line.c_str(),"%d,%f,%d",&sec,&t,&oldPWM)==3);
    if(n==0)c.reset(t);
    const int p=c.update(t,45,n==0?1:sec-prev,217);
    assert(p>=0 && p<=217);
    if(sec==746||sec==793||sec==816||sec==830||sec==882){
      std::printf("Replay at %d s, T %.2f C: measured SW4 PWM %d; hypothetical SW5 PWM %d\n",sec,t,oldPWM,p);
      if(sec==793){assert(p<oldPWM && p<=80);saw44=true;}
      if(sec==816){assert(p<=40 && p<oldPWM);saw45=true;}
      if(sec==830){assert(p==0);sawCut=true;}
    }
    prev=sec;++n;
  }
  assert(n==883 && saw44 && saw45 && sawCut);
}
int main(){
  thermalUnitTests();
  humidityUnitTests();
  simulatedChambers();
  replay();
  std::puts("PASS: control math, humidity regression, 16 numerical models, 883 measured-input replay records.");
}
