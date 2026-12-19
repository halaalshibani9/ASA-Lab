// ASA-Lab Smart | Original dashboard + GC9A01 + thermal UART + optional optical
// Access on Android: join ASA-Lab-Storage (password in code), open http://192.168.4.1
// USB Serial 115200: DATA,t,h,mode,r,g,b,c,ratio,unoOnline,opticalReady
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include <driver/gpio.h>
#include <math.h>
#include <stdlib.h>
#define ENABLE_OPTICAL 1 // Preserve the optical-enabled experimental configuration
#if ENABLE_OPTICAL
#include <Adafruit_TCS34725.h>
#endif
#include <Arduino_GFX_Library.h>
#include "dashboard.h"
#include "ControlProtocol.h"

const char* AP_NAME = "ASA-Lab-Storage";
const char* AP_PASSWORD = "12345678"; // Demo ONLY: replace with strong password later.
#define TFT_DC 25
#define TFT_CS 33
#define TFT_SCK 14
#define TFT_MOSI 13
#define TFT_RST 32
#define GREEN_LIGHT 18
#define UNO_BUS 27 // same GPIO for both directions; external 3.3 V pull-up required
// RX uses the exact Serial2 mapping that passed the standalone test.
// GPIO26 is a dummy TX pin and must remain physically unconnected.
// GPIO27's GPIO output is independently routed and permanently open-drain.
const gpio_num_t UNO_GPIO=GPIO_NUM_27;
bool unoLinkReady=false;
portMUX_TYPE unoTxMux=portMUX_INITIALIZER_UNLOCKED;
bool beginUnoLink(){
  Serial2.setRxBufferSize(1024);
  Serial2.begin(9600,SERIAL_8N1,27,26);
  if(!Serial2)return false;
  if(gpio_set_level(UNO_GPIO,1)!=ESP_OK)return false; // released before enabling output
  esp_rom_gpio_connect_out_signal(UNO_BUS,SIG_GPIO_OUT_IDX,false,false);
  if(gpio_set_direction(UNO_GPIO,GPIO_MODE_INPUT_OUTPUT_OD)!=ESP_OK)return false;
  esp_rom_gpio_connect_in_signal(UNO_BUS,U2RXD_IN_IDX,false);
  gpio_pullup_dis(UNO_GPIO);gpio_pulldown_dis(UNO_GPIO);
  return true;
}
// Same 8N1 bit sequence and 104 us delays as the successful ESP32 test.
// Use the GPIO driver rather than digitalWrite, because Serial2 owns the RX pin.
void sendUnoByte(uint8_t b){
  portENTER_CRITICAL(&unoTxMux);
  gpio_set_level(UNO_GPIO,0);delayMicroseconds(104);
  for(int i=0;i<8;i++){
    gpio_set_level(UNO_GPIO,b & 1);delayMicroseconds(104);b >>= 1;
  }
  gpio_set_level(UNO_GPIO,1);delayMicroseconds(104);
  portEXIT_CRITICAL(&unoTxMux);
}
#define BG 0x1082
#define WHITE_C 0xFFFF
#define MUTED 0xB5B6
#define SOFT_GREEN 0x84F0
#define GOLD 0xD5A8
#define RED_C 0xF800

Arduino_DataBus *bus=new Arduino_ESP32SPI(TFT_DC,TFT_CS,TFT_SCK,TFT_MOSI,-1);
Arduino_GFX *gfx=new Arduino_GC9A01(bus,TFT_RST,0,true);
#if ENABLE_OPTICAL
Adafruit_TCS34725 tcs(TCS34725_INTEGRATIONTIME_50MS,TCS34725_GAIN_4X);
#endif
WebServer server(80);
float t=NAN,h=NAN,limit=NAN;
int pwm=0,mode=3,mist=0;
float rhTarget=NAN;
long elapsed=-1,nextSample=-1;
unsigned long eventId=0,duration=0,unoSeq=0,unoSeconds=0;
char lastEvent[40]="READY";
bool rhOK=false,thermalProtocol=false,displayReady=false;
bool received=false,opticalReady=false;
uint16_t r=0,g=0,b=0,c=0;
unsigned long lastUno=0,lastOptical=0,lastScreen=0,lastStream=0;
bool controlPending=false, controlSent=false;
unsigned long requestId=0, requestAt=0, requestSeq=0, ackId=0, lastReadyAt=0;
char requestVerb[12]="", requestArg[16]="-", ackResult[32]="NONE";
bool readySeen=false, stopSeen=false;
unsigned long stopQueuedAt=0;
char usbCmd[64]; size_t usbLen=0; bool usbOverflow=false;
char rxLine[220]; size_t rxPos=0; bool rxOverflow=false;

bool unoOnline() { return received && millis()-lastUno < 6000UL; }
bool remoteReady(){return unoOnline()&&thermalProtocol&&readySeen&&millis()-lastReadyAt<3500UL;}
void finishControl(const char* result){
  ackId=requestId;strncpy(ackResult,result,sizeof(ackResult)-1);ackResult[sizeof(ackResult)-1]='\0';
  controlPending=false;controlSent=false;
  Serial.print("CONTROL,");Serial.print(ackId);Serial.print(',');Serial.println(ackResult);
}
void handleControlLine(char* line){
  if(!strncmp(line,"RXREADY,",8)){
    unsigned long slot;if(!readUInt(line+8,slot)||!unoOnline()||!thermalProtocol||slot!=unoSeq)return;
    readySeen=true;lastReadyAt=millis();
    if(controlPending&&!controlSent&&slot!=requestSeq&&millis()-requestAt<4000UL){
      char frame[80];snprintf(frame,sizeof(frame),"CMD,%lu,%lu,%s,%s",requestId,slot,requestVerb,requestArg);
      char wire[96];int n=snprintf(wire,sizeof(wire),"%s,%u\n",frame,(unsigned)controlCRC(frame));
      delay(5); // allow Uno RX to become active after RXREADY
      if(n>0 && n<(int)sizeof(wire) && unoLinkReady){
        for(int i=0;i<n;i++)sendUnoByte((uint8_t)wire[i]);
        // RX sees our own CMD frame; the line parser ignores CMD frames.
        // Do not flush RX here: the Uno ACK may already be arriving.
        controlSent=true;
      }else finishControl("TX_ERROR");
    }
    return;
  }
  if(!strncmp(line,"ACK,",4)&&verifyCRC(line)){
    char* comma=strchr(line+4,',');if(!comma)return;*comma='\0';unsigned long id;
    if(!readUInt(line+4,id)||!controlPending||!controlSent||id!=requestId)return;
    const char* result=comma+1;if(!*result||strlen(result)>=sizeof(ackResult))return;
    for(const char* q=result;*q;q++)if(!((*q>='A'&&*q<='Z')||*q=='_'))return;
    finishControl(result);
  }
}
String jFloat(float v,int d) { return isfinite(v)?String(v,d):String("null"); }
String webStatus() {
  if(!unoOnline()) return "DISCONNECTED";
  if((mode==9||mode==10||mode==11||mode==12) && isfinite(t) && isfinite(limit) && t>=limit+3.0f)return "HIGH TEMPERATURE";
  switch(mode) {
    case 0:return "NORMAL"; case 3:return "SENSOR FAULT";
    case 4:return "HIGH TEMPERATURE"; case 5:return "HIGH HUMIDITY";
    case 6:return "CRITICAL"; case 7:return "LOW TEMPERATURE";
    case 8:return "STOPPED"; case 9:return "BOOST"; case 10:return "PID";
    case 11:return "PID - RH SENSOR ERROR"; case 12:return "BOOST - RH SENSOR ERROR";
    default:return "UNKNOWN";
  }
}
// New Arduino frame: DATA,seq,seconds,temp,rh,target,rhTarget,pwm,mode,mist,elapsed,next,rhOK,eventId,event,duration
// Legacy T,... remains accepted for old Uno firmware.
void parseLine(char *str) {
  float tt,hh,ll,rr; int pp,mm,mi,ok,used=0;
  unsigned long seq,seconds,eid,du; long el,nx;
  char m[12],ev[40];
  if(sscanf(str,"DATA,%lu,%lu,%f,%f,%f,%f,%d,%11[^,],%d,%ld,%ld,%d,%lu,%39[^,],%lu%n",
    &seq,&seconds,&tt,&hh,&ll,&rr,&pp,m,&mi,&el,&nx,&ok,&eid,ev,&du,&used)==15 && str[used]=='\0') {
    int code=-1;
    if(!strcmp(m,"STOP"))code=8;
    else if(!strcmp(m,"BOOST"))code=ok?9:12;
    else if(!strcmp(m,"PID"))code=ok?10:11;
    else if(!strcmp(m,"FAULT"))code=3;
    if(code<0 || pp<0 || pp>255 || mi<0 || mi>1 || ok<0 || ok>1 ||
       !isfinite(ll) || !isfinite(rr) || (ok && (!isfinite(hh)||hh<0||hh>100)) ||
       ((code==9||code==10||code==11||code==12)&&!isfinite(tt)))return;
    // Event names are sent as uppercase letters, underscores or digits only.
    for(size_t i=0;ev[i];++i)if(!((ev[i]>='A'&&ev[i]<='Z')||ev[i]=='_'||(ev[i]>='0'&&ev[i]<='9')))return;
    t=tt;h=ok?hh:NAN;limit=ll;rhTarget=rr;pwm=pp;mode=code;mist=mi;
    rhOK=ok;elapsed=el;nextSample=nx;eventId=eid;duration=du;
    if(received&&thermalProtocol&&(seconds<unoSeconds||seq<unoSeq)){
      if(controlPending)finishControl("UNO_RESTARTED");readySeen=false;
    }
    unoSeq=seq;unoSeconds=seconds;strcpy(lastEvent,ev);thermalProtocol=true;lastUno=millis();received=true;return;
  }
  if(sscanf(str,"T,%f,%f,%f,%d,%d,%d%n",&tt,&hh,&ll,&pp,&mm,&mi,&used)==6 && str[used]=='\0') {
    t=tt; h=hh; limit=ll; pwm=pp; mode=mm; mist=mi;
    thermalProtocol=false;rhTarget=NAN;elapsed=nextSample=-1;rhOK=isfinite(h);lastUno=millis();received=true;
  }
}
void readUno() {
  if(!unoLinkReady)return;
  while(Serial2.available()) {
    int byteIn=Serial2.read();if(byteIn<0)break;
    char ch=(char)byteIn;
    if(ch=='\n') { if(!rxOverflow){rxLine[rxPos]='\0';if(!strncmp(rxLine,"RXREADY,",8)||!strncmp(rxLine,"ACK,",4))handleControlLine(rxLine);else parseLine(rxLine);}rxPos=0;rxOverflow=false; }
    else if(ch!='\r') {
      if(!rxOverflow && rxPos<sizeof(rxLine)-1)rxLine[rxPos++]=ch;
      else rxOverflow=true;
    }
  }
}
void centered(const String &s,int y,uint16_t color,int size) {
  gfx->setTextSize(size);gfx->setTextColor(color);
  gfx->setCursor(max(0,(240-(int)s.length()*6*size)/2),y);gfx->print(s);
}
void screen() {
  if(!displayReady)return;
  gfx->fillScreen(BG);
  gfx->drawCircle(120,120,117,MUTED);
  centered("ASA-Lab",21,WHITE_C,2);
  gfx->drawLine(45,48,195,48,MUTED);
  if(unoOnline()) {
    centered("STORAGE MONITOR",61,MUTED,1);
    centered(isfinite(t)?String(t,1)+" C":"TEMP ERROR",78,isfinite(t)?WHITE_C:RED_C,2);
    centered(isfinite(h)?String(h,1)+" %RH":"HUM ERROR",107,isfinite(h)?WHITE_C:RED_C,2);
    centered(webStatus(),137,(mode==0||mode==8||mode==9||mode==10)?SOFT_GREEN:RED_C,1);
  } else {
    centered("NO UNO DATA",87,GOLD,2);
    centered("CHECK D10 / GPIO27",117,MUTED,1);
  }
  gfx->drawLine(48,160,192,160,MUTED);
  if(opticalReady) {
    float ratio=c?(100.0f*g/c):NAN;
    centered(isfinite(ratio)?"G/C "+String(ratio,1)+"%":"G/C --",175,WHITE_C,2);
    centered("NOT CALIBRATED",205,GOLD,1);
  } else if(!ENABLE_OPTICAL) {
    centered("OPTICAL PAUSED",175,MUTED,1);
    centered(unoOnline()?"PWM "+String(pwm)+" / 255":"WAITING",195,WHITE_C,1);
  } else centered("OPTICAL ERROR",186,RED_C,1);
}
void api() {
  bool online=unoOnline();
  float ratio=opticalReady&&c?(100.0f*g/c):NAN;
  String s; s.reserve(330);
  s="{\"unoConnected\":"+String(online?"true":"false");
  s+=",\"temperature\":"+(online?jFloat(t,2):String("null"));
  s+=",\"humidity\":"+(online?jFloat(h,1):String("null"));
  s+=",\"target\":"+(online?jFloat(limit,1):String("null"));
  s+=",\"heaterPWM\":"+String(online?pwm:0);
  s+=",\"mode\":"+String(online?mode:-1);
  s+=",\"mist\":"+String(online?mist:0);
  s+=",\"state\":\""+webStatus()+"\"";
  s+=",\"opticalReady\":"+String(opticalReady?"true":"false");
  s+=",\"r\":"+String(r)+",\"g\":"+String(g)+",\"b\":"+String(b)+",\"c\":"+String(c);
  s+=",\"ratio\":"+jFloat(ratio,2);
  s+=",\"opticalEnabled\":"+String(ENABLE_OPTICAL?"true":"false");
  s+=",\"rhTarget\":"+(online?jFloat(rhTarget,1):String("null"));
  s+=",\"elapsed\":"+String(online&&thermalProtocol?elapsed:-1);
  s+=",\"nextSample\":"+String(online&&thermalProtocol?nextSample:-1);
  s+=",\"eventId\":"+String(online&&thermalProtocol?eventId:0);
  s+=",\"event\":\""+String(online&&thermalProtocol?lastEvent:"")+"\"";
  s+=",\"unoSeconds\":"+String(online&&thermalProtocol?unoSeconds:0);
  s+=",\"controlReady\":"+String(remoteReady()?"true":"false");
  s+=",\"ackId\":"+String(ackId)+",\"ackResult\":\""+String(ackResult)+"\"";
  s+=",\"uptimeMs\":"+String(millis())+"}";
  server.sendHeader("Cache-Control","no-store");
  server.send(200,"application/json",s);
}
// Unified optical data frame for both USB and laptop Wi-Fi analyzer.
// DATA,t,h,mode,r,g,b,c,G/C-percent,uno_online,optical_ready
String analyzerFrame() {
  bool online=unoOnline();
  float ratio=opticalReady&&c?(100.0f*g/c):NAN;
  String frame;
  frame.reserve(110);
  frame="DATA,";
  frame+=online?String(t,2):String("nan"); frame+=',';
  frame+=online?String(h,1):String("nan"); frame+=',';
  frame+=String(online?mode:-1); frame+=',';
  frame+=String(r); frame+=',';
  frame+=String(g); frame+=',';
  frame+=String(b); frame+=',';
  frame+=String(c); frame+=',';
  frame+=isfinite(ratio)?String(ratio,4):String("nan"); frame+=',';
  frame+=String(online?1:0); frame+=',';
  frame+=String(opticalReady?1:0);
  if(thermalProtocol) {
    frame+=',';frame+=online?String(limit,1):String("nan");
    frame+=',';frame+=online?String(rhTarget,1):String("nan");
    frame+=',';frame+=String(online?pwm:0);
    frame+=',';frame+=String(online?mist:0);
    frame+=',';frame+=String(online?elapsed:-1);
    frame+=',';frame+=String(online?nextSample:-1);
    frame+=',';frame+=String(online?eventId:0);
    frame+=',';frame+=online?String(lastEvent):String("DISCONNECTED");
    frame+=',';frame+=String(online?unoSeconds:0);
    frame+=',';frame+=String(ENABLE_OPTICAL?1:0);
    frame+=',';frame+=String(ackId);frame+=',';frame+=String(ackResult);frame+=',';frame+=String(remoteReady()?1:0);
  }
  return frame;
}
void streamUsb() {
  Serial.println(analyzerFrame());
}
void analyzerWiFi() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200,"text/plain; charset=utf-8",analyzerFrame()+"\n");
}
bool queueControl(unsigned long id,const char* verb,const char* arg){
  bool stop=!strcmp(verb,"STOP"),start=!strcmp(verb,"START"),set=!strcmp(verb,"SETTEMP"),setRH=!strcmp(verb,"SETRH");
  if(!id||(!stop&&!start&&!set&&!setRH)||!remoteReady()||id==ackId||(controlPending&&id==requestId))return false;
  if(controlPending&&!stop)return false; // STOP may supersede a queued/in-flight command
  if(!stop&&(mode==3||!isfinite(t)||t>=50.0f))return false;
  if(start&&(mode!=8||(stopSeen&&millis()-stopQueuedAt<5000UL)))return false;
  if(set||setRH){char* end;double n=strtod(arg,&end);if(end==arg||*end||!isfinite(n)||n<(setRH?40:25)||n>(setRH?80:45))return false;
    snprintf(requestArg,sizeof(requestArg),"%s",String(round(n*10.0)/10.0,1).c_str());
  }else strcpy(requestArg,"-");
  if(stop){stopSeen=true;stopQueuedAt=millis();}
  requestId=id;strcpy(requestVerb,verb);requestAt=millis();requestSeq=unoSeq;controlPending=true;controlSent=false;return true;
}
void controlApi(){
  unsigned long id;
  if(server.header("X-ASA-Control")!="control"||!server.hasArg("id")||!server.hasArg("action")||!readUInt(server.arg("id").c_str(),id)){
    server.send(400,"text/plain","Missing control header/id/action");return;
  }
  if(!queueControl(id,server.arg("action").c_str(),server.arg("target").c_str())){
    server.send(409,"text/plain","Rejected: check new firmware, RXREADY, live Uno state, target range and pending command");return;
  }
  server.send(202,"text/plain","Queued; not yet confirmed by Arduino");
}
void readUsbControl(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='\n'||ch=='\r'){
      if(usbLen&&!usbOverflow){usbCmd[usbLen]='\0';
        char* save;char* tag=strtok_r(usbCmd,",",&save);char* ids=strtok_r(NULL,",",&save);char* verb=strtok_r(NULL,",",&save);char* arg=strtok_r(NULL,",",&save);unsigned long id;
        if(tag&&ids&&verb&&arg&&!strcmp(tag,"CTRL")&&readUInt(ids,id)&&!strtok_r(NULL,",",&save)){
          bool ok=queueControl(id,verb,arg);
          Serial.print(ok?"CONTROL_QUEUED,":"CONTROL_REJECTED,");Serial.println(id);
        }
      }
      usbLen=0;usbOverflow=false;
    }else if(!usbOverflow&&usbLen<sizeof(usbCmd)-1)usbCmd[usbLen++]=ch;
    else usbOverflow=true;
  }
}
void serviceControl(){
  if(controlPending&&(millis()-requestAt>4500UL||!unoOnline()))finishControl(controlSent?"NO_ACK":"NOT_SENT");
}

void setup() {
  Serial.begin(115200);
  unoLinkReady=beginUnoLink();
  Serial.println(unoLinkReady?"SW3 SINGLE WIRE UART READY":"SW3 SINGLE WIRE UART FAILED");
  pinMode(GREEN_LIGHT,OUTPUT);digitalWrite(GREEN_LIGHT,LOW);
  displayReady=gfx->begin();
  if(displayReady){gfx->setRotation(2);gfx->fillScreen(BG);centered("ASA-Lab",108,WHITE_C,2);}
  else Serial.println("DISPLAY FAILED - Wi-Fi continues");
#if ENABLE_OPTICAL
  Wire.begin(21,22);
  opticalReady=tcs.begin();
  digitalWrite(GREEN_LIGHT,opticalReady?HIGH:LOW);
  Serial.println(opticalReady?"OPTICAL READY":"OPTICAL NOT FOUND");
#else
  opticalReady=false;Serial.println("OPTICAL PAUSED");
#endif
  WiFi.mode(WIFI_AP);
  bool ok=WiFi.softAP(AP_NAME,AP_PASSWORD);
  server.on("/",HTTP_GET,[](){server.send_P(200,"text/html; charset=utf-8",DASHBOARD_HTML);});
  const char* controlHeaders[]={"X-ASA-Control"};server.collectHeaders(controlHeaders,1);
  server.on("/api",HTTP_GET,api);
  server.on("/control",HTTP_POST,controlApi);
  server.on("/analyzer",HTTP_GET,analyzerWiFi);
  server.onNotFound([](){server.send(404,"text/plain","Not found");});
  server.begin();
  Serial.println(ok?"Wi-Fi AP READY":"Wi-Fi AP FAILED");
  Serial.print("Network: ");Serial.println(AP_NAME);
  Serial.print("Open phone browser: http://");Serial.println(WiFi.softAPIP());
  Serial.println("USB optical stream: DATA,... at 115200 baud");
  Serial.println("Wi-Fi analyzer: http://192.168.4.1/analyzer");
}
void loop() {
  readUno();readUsbControl();server.handleClient();serviceControl();
  unsigned long now=millis();
#if ENABLE_OPTICAL
  if(!controlPending && opticalReady && now-lastOptical>=1000UL) {
    lastOptical=now;tcs.getRawData(&r,&g,&b,&c);
  }
#endif
  if(!controlPending && now-lastScreen>=1500UL) {lastScreen=now;screen();}
  if(now-lastStream>=2000UL) {lastStream=now;streamUsb();}
}
