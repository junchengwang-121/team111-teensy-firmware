#include <Arduino.h>
#include <IntervalTimer.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "config.h"

// 20 kHz tick; step high and low each last at least one tick.
IntervalTimer timer;
volatile int32_t position[2] = {0,0}, destination[2] = {0,0};
volatile bool moving=false, pulse[2]={false,false};
volatile uint32_t phase[2]={0,0}, increment[2]={0,0};
volatile int direction[2]={1,1};
bool homed=false, armed=false, fault=false;
char input[160]; size_t used=0; bool overflow=false;
uint32_t lastContact=0, lastPlan=0, lastStatus=0;
double pathLength=0, progressSpeed=0, pathAccel=0, pathMax=0;
int32_t startPosition[2]; double distanceAxis[2];

void tick() {
  for(int a=0;a<2;a++){
    if(pulse[a]){digitalWriteFast(STEP_PIN[a],LOW);pulse[a]=false;continue;}
    if(!moving || position[a]==destination[a]) continue;
    phase[a]+=increment[a];
    if(phase[a]>=20000){
      phase[a]-=20000; position[a]+=direction[a];
      digitalWriteFast(STEP_PIN[a],HIGH); pulse[a]=true;
    }
  }
  if(moving && position[0]==destination[0] && position[1]==destination[1])
    moving=false;
}
void outputs(bool on){
  if(!HARDWARE_VERIFIED)return;
  for(int a=0;a<2;a++)digitalWrite(ENABLE_PIN[a],on?ENABLE_LEVEL:!ENABLE_LEVEL);
}
void halt(bool failed){
  noInterrupts();moving=false;
  for(int a=0;a<2;a++){increment[a]=0;phase[a]=0;
    if(HARDWARE_VERIFIED)digitalWrite(STEP_PIN[a],LOW);pulse[a]=false;}
  interrupts();
  outputs(false);armed=false;homed=false;fault=failed;
}
void reply(const char* text){if(Serial.availableForWrite()>static_cast<int>(strlen(text)+2))Serial.println(text);}
void status(){
  int32_t p[2];bool m;
  noInterrupts();p[0]=position[0];p[1]=position[1];m=moving;interrupts();
  char out[150];
  snprintf(out,sizeof(out),"STATUS %s HOMED=%d ARMED=%d YAW_CMD=%.5f Z_CMD=%.5f HW=%d",
    fault?"FAULT":m?"MOVING":homed?"IDLE":"UNHOMED",homed,armed,
    p[0]/STEPS_PER_UNIT[0],p[1]/STEPS_PER_UNIT[1],HARDWARE_VERIFIED);
  reply(out);
}
void command(char* s){
  if(!strcmp(s,"PING")){lastContact=millis();reply("PONG");return;}
  if(!strcmp(s,"STATUS")){status();return;}
  if(!strcmp(s,"STOP")){halt(false);reply("OK STOP REHOME_REQUIRED");return;}
  if(!strcmp(s,"ESTOP")){halt(true);reply("OK ESTOP");return;}
  if(!strcmp(s,"RESET")){if(moving){reply("ERR BUSY");return;}fault=false;reply("OK RESET");return;}
  if(!strcmp(s,"ARM")){
    if(!HARDWARE_VERIFIED){reply("ERR HARDWARE_NOT_VERIFIED");return;}
    if(fault||!homed){reply("ERR NOT_READY");return;}
    armed=true;outputs(true);lastContact=millis();reply("OK ARM");return;
  }
  double y,z,scale;char extra;
  if(sscanf(s,"HOME %lf %lf %c",&y,&z,&extra)==2 && !strncmp(s,"HOME ",5)){
    if(moving||armed||fault){reply("ERR NOT_READY");return;}
    if(!isfinite(y)||!isfinite(z)||y<MIN_POS[0]||y>MAX_POS[0]||z<MIN_POS[1]||z>MAX_POS[1]){reply("ERR RANGE");return;}
    noInterrupts();position[0]=lround(y*STEPS_PER_UNIT[0]);position[1]=lround(z*STEPS_PER_UNIT[1]);interrupts();
    homed=true;reply("OK HOME");return;
  }
  if(sscanf(s,"MOVE %lf %lf %lf %c",&y,&z,&scale,&extra)==3 && !strncmp(s,"MOVE ",5)){
    if(!armed||!homed||fault||moving){reply("ERR NOT_READY");return;}
    if(!isfinite(y)||!isfinite(z)||!isfinite(scale)||scale<=0||scale>1||
       y<MIN_POS[0]||y>MAX_POS[0]||z<MIN_POS[1]||z>MAX_POS[1]){reply("ERR RANGE");return;}
    double target[2]={y,z};pathMax=1e9;pathAccel=1e9;pathLength=1;progressSpeed=0;
    noInterrupts();
    for(int a=0;a<2;a++){
      startPosition[a]=position[a];destination[a]=lround(target[a]*STEPS_PER_UNIT[a]);
      distanceAxis[a]=abs(destination[a]-position[a]);
      direction[a]=destination[a]>=position[a]?1:-1;phase[a]=increment[a]=0;
      digitalWrite(DIR_PIN[a],(direction[a]>0)^DIR_INVERT[a]);
      if(distanceAxis[a]>0){
        pathMax=fmin(pathMax,fmin(MAX_SPEED[a]*STEPS_PER_UNIT[a]*scale,5000.0)/distanceAxis[a]);
        pathAccel=fmin(pathAccel,MAX_ACCEL[a]*STEPS_PER_UNIT[a]/distanceAxis[a]);
      }
    }
    moving=distanceAxis[0]>0||distanceAxis[1]>0;interrupts();
    lastContact=lastPlan=millis();reply(moving?"OK MOVE":"DONE");return;
  }
  reply("ERR COMMAND");
}
void setup(){
  pinMode(LED_BUILTIN,OUTPUT);
  if(HARDWARE_VERIFIED){
    for(int a=0;a<2;a++){
      digitalWrite(ENABLE_PIN[a],!ENABLE_LEVEL);pinMode(ENABLE_PIN[a],OUTPUT);
      digitalWrite(STEP_PIN[a],LOW);pinMode(STEP_PIN[a],OUTPUT);pinMode(DIR_PIN[a],OUTPUT);
    }
    timer.begin(tick,50);
  }
}
void loop(){
  for(int n=0;n<64&&Serial.available();n++){
    char c=Serial.read();
    if(c=='\r')continue;
    if(c=='\n'){
      input[used]=0;
      if(overflow)reply("ERR LINE");else if(used)command(input);
      used=0;overflow=false;
    }else if(c<32||c>126||used>=sizeof(input)-1)overflow=true;
    else input[used++]=c;
  }
  uint32_t now=millis();
  if(armed&&(!Serial||now-lastContact>HEARTBEAT_MS)){halt(true);reply("FAULT COMMUNICATION");}
  if(moving&&now-lastPlan>=1){
    double dt=fmin((now-lastPlan)/1000.0,0.02);lastPlan=now;
    double remaining=0;
    noInterrupts();
    for(int a=0;a<2;a++)if(distanceAxis[a]>0)
      remaining=fmax(remaining,abs(destination[a]-position[a])/distanceAxis[a]);
    interrupts();
    double desired=fmin(pathMax,sqrt(2*pathAccel*remaining));
    progressSpeed= fmin(desired,progressSpeed+pathAccel*dt);
    noInterrupts();
    for(int a=0;a<2;a++)increment[a]=lround(progressSpeed*distanceAxis[a]);
    interrupts();
  }
  static bool previousMoving=false;
  if(previousMoving&&!moving&&!fault)reply("DONE");
  previousMoving=moving;
  if(now-lastStatus>=200){lastStatus=now;status();}
  digitalWrite(LED_BUILTIN, fault?((now/150)%2):armed);
}
