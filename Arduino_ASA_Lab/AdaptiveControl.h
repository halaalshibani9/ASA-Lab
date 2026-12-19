#pragma once
#include <math.h>
// SW5 prototype: thermal-only revision after the measured SW4 overshoot.
namespace asa {
static inline float clamp(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
struct ThermalRegulator {
  float iPWM=0.0f, previous=NAN, rate=0.0f;
  bool boost=false, seedPending=true;
  void reset(float temperature){
    iPWM=0;previous=temperature;rate=0;boost=false;seedPending=true;
  }
  // Keep measured trend across setpoint changes; reinitialize the hold estimate.
  void retarget(){iPWM=0;boost=false;seedPending=true;}
  int update(float temperature,float target,float dt,int maxPWM){
    if(!isfinite(temperature)||!isfinite(target)||!isfinite(dt)||dt<=0||maxPWM<=0){
      reset(temperature);return 0;
    }
    // SW5: longer positive-slope prediction after the measured SW4 overshoot.
    const float KP=30.0f, HEAT_PREDICT_S=105.0f, COOL_PREDICT_S=25.0f, FILTER_S=10.0f;
    const float KI_UP=0.09f, KI_DOWN=0.28f, KI_COAST=0.07f;
    dt=clamp(dt,0.25f,2.5f);
    float raw=isfinite(previous)?(temperature-previous)/dt:0.0f;
    raw=clamp(raw,-0.30f,0.30f);
    rate+=(dt/(FILTER_S+dt))*(raw-rate);
    previous=temperature;
    const float e=target-temperature, m=(float)maxPWM;
    if(seedPending){
      // Conservative initial hold estimate from start-to-target difference,
      // not a measured heat-loss coefficient or an ambient sensor measurement.
      iPWM=clamp(3.5f*e,0.0f,0.60f*m);
      seedPending=false;
    }
    float predictedError=e-(rate>0.0f?HEAT_PREDICT_S:COOL_PREDICT_S)*rate;
    // Near the target, limit the command to a small margin above the learned hold.
    float cap=clamp(iPWM+25.0f+20.0f*fmaxf(e,0.0f),0.0f,m);
    // Learn heat-loss compensation only near target AND during a slow approach.
    // Bounded step size and conditional integration prevent large bias windup.
    float candidate=clamp(iPWM+(e>0.0f?KI_UP*fminf(e,1.5f):KI_DOWN*e)*dt,0.0f,0.90f*m);
    if(e<0.0f || (e>0.0f && e<=5.0f && rate<=0.012f &&
       predictedError>0.0f && KP*predictedError+candidate<=cap))iPWM=candidate;
    if(e>=0.0f && predictedError<0.0f && rate>0.010f)
      iPWM=clamp(iPWM+KI_COAST*predictedError*dt,0.0f,0.90f*m);
    if(e<=-3.0f){iPWM=0;boost=false;return 0;}
    if(e<=-0.25f){boost=false;return 0;} // unchanged target-relative cutoff
    float out=clamp(KP*predictedError+iPWM,0.0f,cap);
    boost=out>=m-0.5f && e>3.0f;
    return (int)(out+0.5f);
  }
};

// Humidity errors are percentage points. Relay-controlled mister; never PWM a relay.
// Provisional pulse limits; verify that the installed mister permits power cycling.
struct HumidityRegulator {
  bool warm=false, demand=false, blocked=false;
  float baseline=NAN;
  unsigned long strongOnMs=0;
  void clearProgress(){baseline=NAN;strongOnMs=0;}
  void reset(){warm=false;demand=false;blocked=false;clearProgress();}
  void retarget(){warm=false;demand=false;clearProgress();} // does NOT clear a mist fault
  bool temperatureReady(float temperature,float target){
    if(!isfinite(temperature)||!isfinite(target)){warm=false;return false;}
    // Do not add large amounts of moisture while the chamber is still cold.
    if(temperature<target-3.5f)warm=false;
    else if(temperature>=target-1.5f)warm=true;
    if(!warm){demand=false;clearProgress();}
    return warm;
  }
  unsigned long pulseMs(float target,float measured){
    if(blocked||!isfinite(target)||!isfinite(measured)||measured<0||measured>100){
      demand=false;return 0;
    }
    float deficit=target-measured;
    if(deficit<=2.0f || measured>=80.0f){demand=false;return 0;}
    if(deficit>=4.0f)demand=true;
    if(!demand)return 0;
    if(deficit>=25.0f)return 20000UL;
    if(deficit>=12.0f)return 15000UL;
    if(deficit>=6.0f)return 8000UL;
    return 3000UL;
  }
  static unsigned long waitMs(unsigned long pulse){
    if(pulse>=15000UL)return 15000UL;
    if(pulse>=8000UL)return 20000UL;
    return 30000UL;
  }
  // DHT temperature and RH share the same sampling location. Vapor pressure is
  // a temperature-compensated moisture indicator, NOT a wall-condensation check.
  static float vaporPressure(float temperature,float humidity){
    if(!isfinite(temperature)||temperature<-20.0f||temperature>80.0f||
       !isfinite(humidity)||humidity<0||humidity>100)return NAN;
    return (humidity/100.0f)*0.61094f*expf(17.625f*temperature/(temperature+243.04f));
  }
  // Called only after mixing delay, with a fresh observation and before a new pulse.
  // If >=60 seconds of strong mist commands add no detectable vapor pressure,
  // latch mist OFF until a deliberate STOP/START after hardware inspection.
  bool checkProgress(float target,float humidity,float sensorTemperature){
    if(blocked)return false;
    if(target-humidity<12.0f){clearProgress();return true;}
    float pressure=vaporPressure(sensorTemperature,humidity);
    if(!isfinite(pressure))return false;
    if(!isfinite(baseline)){baseline=pressure;strongOnMs=0;}
    else if(strongOnMs>=60000UL){
      if(pressure-baseline<0.10f){blocked=true;demand=false;return false;}
      baseline=pressure;strongOnMs=0;
    }
    return true;
  }
  void pulseEnded(unsigned long actualOnMs){
    if(isfinite(baseline))strongOnMs+=actualOnMs;
  }
};
}
