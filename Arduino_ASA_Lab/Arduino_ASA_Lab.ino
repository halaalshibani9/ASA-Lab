/* ASA Lab | Arduino Uno | thermal + humidity only
   Explicit local or remote START; latched thermal safety; RH fault disables mist ONLY.
   Verify relay polarity, fan, independent thermal protection before power. */
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DHT.h>
#include <SoftwareSerial.h>
#include <avr/interrupt.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "ControlProtocol.h"
#include "AdaptiveControl.h"

const byte DS_PIN=2, DHT_PIN=4, RPWM=5, LPWM=6, R_EN=7, L_EN=8;
const byte RELAY=9, UART_TX=10, GREEN=11, RED=12, BUZZER=A0, UART_RX=3;
const byte RELAY_ON=LOW, RELAY_OFF=HIGH; // VERIFY with load disconnected
const bool ACTIVE_BUZZER=true;          // false for passive piezo
// Current provisional test range only. Do not raise LIMIT for future experiments without revalidation.
float TARGET=25.0f; // Safer startup default; choose the experimental setpoint before START.
const float TARGET_MIN=25.0f, TARGET_MAX=45.0f;
const float LIMIT=50.0f, TOL=0.5f, ALARM_GAP=3.0f;
const int MAX_PWM=217;
float RH_TARGET=65.0f; // Editable during operation; RAM only.
const float RH_MIN=40.0f, RH_MAX=80.0f;
const unsigned long TEMP_MS=1000UL, RH_MS=2500UL;
unsigned long mistDuration=3000UL, mistWait=30000UL;
asa::ThermalRegulator regulator;
asa::HumidityRegulator humidityRegulator;
// Proposed reminder settings, editable via INTERVAL and DURATION while idle.
unsigned long intervalMinutes=10, durationMinutes=60;
OneWire oneWire(DS_PIN);
DallasTemperature ds(&oneWire);
DHT dht(DHT_PIN,DHT22);
// Uno ATmega328P 16 MHz only. D10 = PB2; never drive HIGH or enable its pull-up.
#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error Select Arduino Uno (ATmega328P, 16 MHz) for this firmware.
#endif
class OpenDrainSerial : public Stream {
  SoftwareSerial rx; // A1 is a dummy TX, deliberately NOT connected to the bus.
public:
  OpenDrainSerial():rx(UART_RX,A1){}
  void begin(){
    DDRB &= ~_BV(DDB2); PORTB &= ~_BV(PORTB2);
    rx.begin(9600); pinMode(UART_RX,INPUT); // disable SoftwareSerial's 5 V weak pull-up
  }
  void listen(){rx.listen();}
  void stopListening(){rx.stopListening();}
  int available() override {return rx.available();}
  int read() override {return rx.read();}
  int peek() override {return rx.peek();}
  void flush() override {}
  using Print::write;
  size_t write(uint8_t b) override {
    // Same bit sequence and delays as the successful standalone Uno test.
    uint8_t old=SREG; noInterrupts();
    DDRB |= _BV(PB2); delayMicroseconds(104);
    for(byte i=0;i<8;i++){
      if(b & 1) DDRB &= ~_BV(PB2);
      else DDRB |= _BV(PB2);
      delayMicroseconds(103);
      b >>= 1;
    }
    DDRB &= ~_BV(PB2); delayMicroseconds(104);
    SREG=old;
    return 1;
  }
};
OpenDrainSerial link;

enum State { IDLE, RUNNING, FAULT };
State state=IDLE;
float temp=NAN, rh=NAN, rhTemperature=NAN;
bool rhSeen=false;
bool tempOK=false, rhOK=false, mist=false, mistUsed=false, timerOn=false;
bool durationNotified=false, highAlarm=false;
unsigned long tempAt=0, rhAt=0, mistAt=0, lastMistEnd=0, startedAt=0;
unsigned long nextReminder=0, seq=0, eventId=0, alarmAt=0;
byte alarmPulses=0;
int pwm=0;
const char* eventName="READY";
char cmd[32]; byte cmdLen=0; bool cmdOverflow=false;
char remoteCmd[64]; byte remoteLen=0; bool remoteOverflow=false;
bool remoteWindow=false; unsigned long lastRemoteId=0;

void event(const char* name, byte pulses=0){
  eventName=name; ++eventId;
  if(pulses){ alarmAt=millis(); alarmPulses=pulses; }
  Serial.print(F("EVENT,")); Serial.println(name);
}
void heaterOff(){
  analogWrite(RPWM,0); analogWrite(LPWM,0);
  digitalWrite(R_EN,LOW); digitalWrite(L_EN,LOW); pwm=0;
}
void heater(int out){
  pwm=constrain(out,0,MAX_PWM);
  // A zero command must also inhibit both half-bridges, as in STOP.
  // A software inhibit is not a substitute for physical overtemperature protection.
  if(pwm==0){heaterOff();return;}
  analogWrite(LPWM,0); analogWrite(RPWM,pwm);
  digitalWrite(R_EN,HIGH); digitalWrite(L_EN,HIGH);
}
void mistOff(){
  digitalWrite(RELAY,RELAY_OFF);
  if(mist){lastMistEnd=millis();mistUsed=true;humidityRegulator.pulseEnded(lastMistEnd-mistAt);}
  mist=false;
}
void mistOn(unsigned long duration){mistDuration=duration;mistWait=asa::HumidityRegulator::waitMs(duration);mistAt=millis();mist=true;digitalWrite(RELAY,RELAY_ON);}
void buzzer(bool on){
  if(ACTIVE_BUZZER) digitalWrite(BUZZER,on?HIGH:LOW);
  else { if(on) tone(BUZZER,2000); else noTone(BUZZER); }
}
void stopOutputs(){heaterOff();mistOff();regulator.reset(temp);timerOn=false;durationNotified=false;highAlarm=false;}
void fault(const char* reason){
  stopOutputs();
  if(state!=FAULT){state=FAULT;event(reason);}
}
void indicators(unsigned long now){
  bool b=false;
  if(state==FAULT){
    digitalWrite(RED,HIGH);digitalWrite(GREEN,LOW); b=(now/500)%2==0;
  } else if(state==RUNNING){
    bool ready=timerOn && tempOK && fabs(temp-TARGET)<=TOL;
    digitalWrite(GREEN,ready && !highAlarm?HIGH:LOW);
    digitalWrite(RED,ready && !highAlarm?LOW:HIGH);
    unsigned long e=now-alarmAt;
    if(highAlarm)b=(now/500)%2==0;
    else if(alarmPulses && e<(unsigned long)alarmPulses*600UL)b=(e%600UL)<300UL;
    else alarmPulses=0;
  } else {digitalWrite(RED,LOW);digitalWrite(GREEN,LOW);alarmPulses=0;}
  buzzer(b);
}
void control(float dt){
  if(state!=RUNNING || !tempOK){heaterOff();return;}
  // Raw independent alarm / absolute limit are unchanged.
  heater(regulator.update(temp,TARGET,dt,MAX_PWM));
}
void humidityControl(unsigned long now){
  if(state!=RUNNING || !tempOK || !rhOK || now-rhAt>RH_MS+2000UL){
    mistOff();humidityRegulator.demand=false;humidityRegulator.clearProgress();return;
  }
  if(!humidityRegulator.temperatureReady(temp,TARGET)){mistOff();return;}
  unsigned long pulse=humidityRegulator.pulseMs(RH_TARGET,rh);
  if(mist){if(now-mistAt>=mistDuration || !pulse)mistOff();return;}
  if(!pulse){if(!humidityRegulator.blocked)humidityRegulator.clearProgress();return;}
  // Minimum relay OFF period plus a fresh DHT sample after mist has ended.
  if(mistUsed && (now-lastMistEnd<mistWait || now-rhAt>=now-lastMistEnd))return;
  if(!humidityRegulator.checkProgress(RH_TARGET,rh,rhTemperature)){
    if(humidityRegulator.blocked)event("MIST_NO_RESPONSE_STOP");
    mistOff();return;
  }
  mistOn(pulse);
}
void timers(unsigned long now){
  if(state!=RUNNING || !tempOK)return;
  if(!timerOn && fabs(temp-TARGET)<=TOL){
    timerOn=true;startedAt=now;nextReminder=intervalMinutes*60000UL;
    durationNotified=false;event("TARGET_REACHED",1);
  }
  if(!timerOn)return;
  unsigned long elapsed=now-startedAt;
  if(!durationNotified && elapsed>=durationMinutes*60000UL){
    durationNotified=true;event("DURATION_REACHED",3); // alert ONLY; no shutdown
    while(nextReminder<=elapsed) nextReminder+=intervalMinutes*60000UL;
  } else if(elapsed>=nextReminder){
    event("SAMPLE_DUE",3);
    do{nextReminder+=intervalMinutes*60000UL;}while(nextReminder<=elapsed);
  }
}
const char* mode(){
  if(state==FAULT)return "FAULT";
  if(state==IDLE)return "STOP";
  if(regulator.boost)return "BOOST";
  return "PID";
}
void sendData(Stream& s,unsigned long now){
  s.print(F("DATA,"));s.print(seq);s.print(',');s.print(now/1000UL);s.print(',');
  if(tempOK)s.print(temp,2);else s.print(F("nan"));s.print(',');
  if(rhOK)s.print(rh,1);else s.print(F("nan"));s.print(',');
  s.print(TARGET,1);s.print(',');s.print(RH_TARGET,1);s.print(',');s.print(pwm);s.print(',');
  s.print(mode());s.print(',');s.print(mist?1:0);s.print(',');
  if(timerOn)s.print((now-startedAt)/1000UL);else s.print(-1);s.print(',');
  if(timerOn){unsigned long e=now-startedAt;s.print(nextReminder>e?(nextReminder-e)/1000UL:0UL);}else s.print(-1);s.print(',');
  s.print(rhOK?1:0);s.print(',');s.print(eventId);s.print(',');s.print(eventName);s.print(',');
  s.println(durationMinutes*60UL);
}
// Validated setpoint changes; neither local nor remote SETTEMP clears a fault.
bool setTarget(const char* text){
  char* end; double n=strtod(text,&end);
  if(end==text || *end!='\0' || !isfinite(n) || n<TARGET_MIN || n>TARGET_MAX ||
     state==FAULT || !tempOK || millis()-tempAt>1500UL || temp>=LIMIT){
    Serial.println(F("SETTEMP REJECTED")); return false;
  }
  float next=round(n*10.0)/10.0;
  if(fabs(next-TARGET)<0.05f){event("TARGET_UNCHANGED");return true;}
  mistOff(); TARGET=next; regulator.retarget(); humidityRegulator.retarget();
  // New experimental scenario: restart timing when the new target is reached.
  timerOn=false; durationNotified=false; highAlarm=false; alarmPulses=0;
  if(state==RUNNING)heater(0); // Re-evaluate at next fresh temperature sample.
  event("TARGET_CHANGED");return true;
}
// RH setting changes are logged but do not restart the sampling timer.
bool setHumidityTarget(const char* text){
  char* end; double n=strtod(text,&end);
  if(end==text || *end!='\0' || !isfinite(n) || n<RH_MIN || n>RH_MAX || state==FAULT){
    Serial.println(F("SETRH REJECTED"));return false;
  }
  float next=round(n*10.0)/10.0;
  if(fabs(next-RH_TARGET)<0.05f){event("RH_TARGET_UNCHANGED");return true;}
  mistOff(); RH_TARGET=next; humidityRegulator.retarget(); event("RH_TARGET_CHANGED");return true;
}
void updateHighAlarm(){
  if(state!=RUNNING || !tempOK){highAlarm=false;return;}
  if(!highAlarm && temp>=TARGET+ALARM_GAP){highAlarm=true;event("TARGET_PLUS_3_ALARM");}
  else if(highAlarm && temp<=TARGET+ALARM_GAP-0.5f){highAlarm=false;event("TARGET_ALARM_CLEARED");}
}
// Shared start/stop logic: remote START never clears a latched fault.
const char* startRequest(){
  if(state==RUNNING)return "ALREADY_RUNNING";
  if(state==FAULT)return "FAULT_RESET_LOCAL";
  if(!tempOK || millis()-tempAt>TEMP_MS+500UL)return "TEMP_INVALID";
  if(temp>=LIMIT)return "OVER_TEMPERATURE";
  regulator.reset(temp);humidityRegulator.reset();timerOn=false;durationNotified=false;state=RUNNING;
  event("SYSTEM_STARTED");return "OK";
}
void stopRequest(){stopOutputs();if(state!=FAULT)state=IDLE;event("MANUAL_STOP");}
void remoteAck(unsigned long id,const char* result){
  char frame[64];snprintf(frame,sizeof(frame),"ACK,%lu,%s",id,result);
  link.stopListening(); delay(8); link.print(frame);link.print(',');link.println(controlCRC(frame)); link.listen();
  Serial.print(F("REMOTE,"));Serial.print(id);Serial.print(',');Serial.println(result);
}
void remoteCommand(char* frame){
  if(!remoteWindow || !verifyCRC(frame))return;
  char* save;char* tag=strtok_r(frame,",",&save);char* ids=strtok_r(NULL,",",&save);
  char* slots=strtok_r(NULL,",",&save);char* verb=strtok_r(NULL,",",&save);
  char* arg=strtok_r(NULL,",",&save);unsigned long id,slot;
  if(!tag||strcmp(tag,"CMD")||!ids||!slots||!verb||!arg||strtok_r(NULL,",",&save)||
    !readUInt(ids,id)||!id||!readUInt(slots,slot)||slot!=seq)return;
  if(id==lastRemoteId){remoteAck(id,"DUPLICATE");return;}
  lastRemoteId=id;const char* result="BAD_COMMAND";
  if(!strcmp(verb,"START")&&!strcmp(arg,"-"))result=startRequest();
  else if(!strcmp(verb,"STOP")&&!strcmp(arg,"-")){stopRequest();result="OK";}
  else if(!strcmp(verb,"SETTEMP"))result=setTarget(arg)?"OK":"TARGET_REJECTED";
  else if(!strcmp(verb,"SETRH"))result=setHumidityTarget(arg)?"OK":"RH_TARGET_REJECTED";
  remoteAck(id,result);
  remoteWindow=false; // one command per telemetry slot
}
void readRemote(){
  while(link.available()){
    char c=link.read();
    if(!remoteWindow){remoteLen=0;remoteOverflow=false;continue;}
    if(c=='\n'||c=='\r'){
      if(remoteLen&&!remoteOverflow){remoteCmd[remoteLen]='\0';remoteCommand(remoteCmd);}
      remoteLen=0;remoteOverflow=false;
    }else if(!remoteOverflow&&remoteLen<sizeof(remoteCmd)-1)remoteCmd[remoteLen++]=c;
    else remoteOverflow=true;
  }
}

void command(){
  if(!strncmp(cmd,"SETTEMP ",8)){setTarget(cmd+8);return;}
  if(!strncmp(cmd,"SETRH ",6)){setHumidityTarget(cmd+6);return;}
  if(!strcmp(cmd,"STOP")){
    stopRequest();return;
  }
  if(!strcmp(cmd,"RESET")){
    stopOutputs();
    if(tempOK && temp<TARGET){state=IDLE;event("RESET_COMPLETE");}
    else {state=FAULT;event("RESET_REJECTED");}return;
  }
  if(!strcmp(cmd,"START")){
    const char* result=startRequest();if(strcmp(result,"OK")){Serial.print(F("START REJECTED: "));Serial.println(result);}return;
  }
  if(state==IDLE && (!strncmp(cmd,"INTERVAL ",9)||!strncmp(cmd,"DURATION ",9))){
    char* end;long n=strtol(cmd+9,&end,10);
    if(*end=='\0' && n>=1 && n<=1440){
      if(cmd[0]=='I')intervalMinutes=n;else durationMinutes=n;
      event("TIMER_SETTINGS_UPDATED");return;
    }
  }
  Serial.println(F("Commands: START / STOP / RESET / SETTEMP 40 / SETRH 65 / INTERVAL 10 / DURATION 60 (minutes, while STOP)"));
}
void readCommands(){
  while(Serial.available()){
    char c=Serial.read();
    if(c=='\r'||c=='\n'){
      if(cmdLen&&!cmdOverflow){cmd[cmdLen]='\0';command();}
      cmdLen=0;cmdOverflow=false;
    }else if(cmdLen<sizeof(cmd)-1&&!cmdOverflow)cmd[cmdLen++]=c;
    else cmdOverflow=true;
  }
}
void setup(){
  // Safe output latches before enabling output drivers. External bias still required.
  digitalWrite(RPWM,LOW);digitalWrite(LPWM,LOW);digitalWrite(R_EN,LOW);digitalWrite(L_EN,LOW);
  pinMode(RPWM,OUTPUT);pinMode(LPWM,OUTPUT);pinMode(R_EN,OUTPUT);pinMode(L_EN,OUTPUT);heaterOff();
  digitalWrite(RELAY,RELAY_OFF);pinMode(RELAY,OUTPUT);mistOff();
  pinMode(GREEN,OUTPUT);pinMode(RED,OUTPUT);pinMode(BUZZER,OUTPUT);buzzer(false);
  Serial.begin(9600);link.begin();link.listen();
  ds.begin();ds.setResolution(12);ds.setWaitForConversion(false);ds.requestTemperatures();
  dht.begin();tempAt=millis();rhAt=millis()-(RH_MS-2000UL);
  Serial.println(F("SW5 UNO OPEN DRAIN 9600"));
  event("READY");Serial.println(F("ASA LAB: START explicitly via USB or ESP32 after safety checks. 9600 baud, Newline."));
}
void loop(){
  readCommands();readRemote();unsigned long now=millis();
  if(mist && now-mistAt>=mistDuration)mistOff();
  if(state==RUNNING && now-tempAt>2500UL){tempOK=false;fault("TEMP_TIMEOUT");}
  bool fresh=false;
  if(now-tempAt>=TEMP_MS){
    float dt=(now-tempAt)/1000.0f;tempAt=now;
    temp=ds.getTempCByIndex(0);ds.requestTemperatures();
    tempOK=isfinite(temp)&&temp>=-20.0f&&temp<=100.0f&&temp!=85.0f&&temp!=DEVICE_DISCONNECTED_C;
    if(!tempOK && state==RUNNING)fault("DS18B20_ERROR");
    else if(tempOK && temp>=LIMIT)fault("OVER_TEMPERATURE");
    control(dt);fresh=true;
  }
  now=millis();
  if(now-rhAt>=RH_MS){
    bool wasOK=rhOK;rhAt=now;rh=dht.readHumidity();rhTemperature=dht.readTemperature(); // cached reading
    rhOK=isfinite(rh)&&rh>=0&&rh<=100&&isfinite(rhTemperature)&&rhTemperature>=-20&&rhTemperature<=80;
    if(!rhOK){mistOff();if(state!=FAULT && (wasOK || !rhSeen))event("DHT22_ERROR_MIST_ONLY");}
    else if(!wasOK && state!=FAULT)event("DHT22_OK");
    rhSeen=true;
  }
  now=millis();timers(now);updateHighAlarm();humidityControl(now);indicators(now);
  if(fresh){
    ++seq;sendData(Serial,now);link.stopListening();sendData(link,now);
    // Open-drain bus: mute local RX during transmission, then reserve a receive slot.
    while(link.available())link.read();remoteLen=0;remoteOverflow=false;remoteWindow=true;
    link.print(F("RXREADY,"));link.println(seq);link.listen();
    unsigned long slotAt=millis();
    while(remoteWindow && millis()-slotAt<220UL){
      readCommands();readRemote();
      unsigned long n=millis();if(mist&&n-mistAt>=mistDuration)mistOff();
      if(state==RUNNING&&n-tempAt>2500UL){tempOK=false;fault("TEMP_TIMEOUT");}
      indicators(n);delay(1);
    }
    remoteWindow=false;remoteLen=0;remoteOverflow=false;
  }
}
