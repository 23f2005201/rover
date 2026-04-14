#include <Servo.h>
#include <EEPROM.h>

/* ================= ARM ================= */
Servo s1,s2,s3,s4,s5,s6;
int p1=90,p2=150,p3=35,p4=140,p5=85,p6=80;
int speedDelay=15;
int activeSet=0;

#define HOME_ADDR 0
#define SET1_ADDR 20
#define SET2_ADDR 400
#define SET3_ADDR 780
#define SET4_ADDR 1160
#define MAX_STEPS 30
int setCount[4]={0,0,0,0};

/* ================= ROVER / AUGER ================= */
#define MOTOR_SPEED 90
#define AUGER_SPEED 250

#define ENA 4
#define IN1 36
#define IN2 34
#define ENB 5
#define IN3 32
#define IN4 30

#define AUGER_ENA 2
#define AUGER_IN1 22
#define AUGER_IN2 24
#define AUGER_ENB 3
#define AUGER_IN3 26
#define AUGER_IN4 28

#define rover2_ENA 12
#define rover2_IN1 38
#define rover2_IN2 40
#define rover2_ENB 13
#define rover2_IN3 42
#define rover2_IN4 44

char robotCmd='S';
char augerCmd='S';

/* ================= BT ARM BUFFER ================= */
String armBuf="";

/* ================= SETUP ================= */
void setup(){
  Serial.begin(9600);
  Serial1.begin(9600);

  s1.attach(6); s2.attach(7); s3.attach(9);
  s4.attach(8); s5.attach(10); s6.attach(11);
  loadHomeFromEEPROM();

  pinMode(ENA,OUTPUT); pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(ENB,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);

  pinMode(AUGER_ENA,OUTPUT); pinMode(AUGER_IN1,OUTPUT);
  pinMode(AUGER_IN2,OUTPUT); pinMode(AUGER_ENB,OUTPUT);
  pinMode(AUGER_IN3,OUTPUT); pinMode(AUGER_IN4,OUTPUT);

  pinMode(rover2_ENA,OUTPUT); pinMode(rover2_IN1,OUTPUT);
  pinMode(rover2_IN2,OUTPUT); pinMode(rover2_ENB,OUTPUT);
  pinMode(rover2_IN3,OUTPUT); pinMode(rover2_IN4,OUTPUT);

  stopRobotMotors();
  stopAugerMotors();
}

/* ================= LOOP ================= */
void loop(){
  while(Serial1.available()){
    char c = Serial1.read();

    /* ----- ROVER COMMANDS (HARD RESERVED) ----- */
    if(c=='F'||c=='B'||c=='L'||c=='R'||c=='S'){
      robotCmd=c;
      continue;
    }

    /* ----- AUGER COMMANDS (HARD RESERVED) ----- */
    if(c=='U'||c=='D'||c=='G'||c=='Z'||c=='Y'){
      augerCmd=c;
      continue;
    }

    /* ----- ARM COMMANDS (BUFFERED) ----- */
    armBuf += c;

    // match known arm commands EXACTLY
    if(armBuf.endsWith("RUN")){
      runSet(getSetBase(activeSet), setCount[activeSet-1]);
      armBuf="";
    }
    else if(armBuf.endsWith("SAVE")){
      saveActiveSet(); armBuf="";
    }
    else if(armBuf.endsWith("AutoHome")){
      autoHome(); armBuf="";
    }
    else if(armBuf.endsWith("X1")){ activeSet=1; armBuf=""; }
    else if(armBuf.endsWith("X2")){ activeSet=2; armBuf=""; }
    else if(armBuf.endsWith("X3")){ activeSet=3; armBuf=""; }
    else if(armBuf.endsWith("X4")){ activeSet=4; armBuf=""; }

    else if(armBuf.startsWith("s")){
      processServoCmd(armBuf);
      armBuf="";
    }

    if(armBuf.length()>20) armBuf=""; // safety
  }

  executeRobot();
  executeAuger();
}

/* ================= ARM ================= */
void processServoCmd(String cmd){
  if(cmd.startsWith("s1")) moveSmooth(s1,p1,cmd.substring(2).toInt());
  else if(cmd.startsWith("s2")) moveSmooth(s2,p2,cmd.substring(2).toInt());
  else if(cmd.startsWith("s3")) moveSmooth(s3,p3,cmd.substring(2).toInt());
  else if(cmd.startsWith("s4")) moveSmooth(s4,p4,cmd.substring(2).toInt());
  else if(cmd.startsWith("s5")) moveSmooth(s5,p5,cmd.substring(2).toInt());
  else if(cmd.startsWith("s6")) moveSmooth(s6,p6,cmd.substring(2).toInt());
  else if(cmd.startsWith("ss")) speedDelay=constrain(cmd.substring(2).toInt(),1,50);
}

void moveSmooth(Servo &sv,int &cur,int target){
  target=constrain(target,0,180);
  while(cur!=target){
    cur += (target>cur?1:-1);
    sv.write(cur);
    delay(speedDelay);
  }
}

void moveAllSmooth(int a,int b,int c,int d,int e,int f){
  while(p1!=a||p2!=b||p3!=c||p4!=d||p5!=e||p6!=f){
    if(p1!=a) s1.write(p1+=(a>p1?1:-1));
    if(p2!=b) s2.write(p2+=(b>p2?1:-1));
    if(p3!=c) s3.write(p3+=(c>p3?1:-1));
    if(p4!=d) s4.write(p4+=(d>p4?1:-1));
    if(p5!=e) s5.write(p5+=(e>p5?1:-1));
    if(p6!=f) s6.write(p6+=(f>p6?1:-1));
    delay(speedDelay);
  }
}

/* ================= EEPROM ================= */
int getSetBase(int s){ return s==1?SET1_ADDR:s==2?SET2_ADDR:s==3?SET3_ADDR:SET4_ADDR; }

void saveActiveSet(){
  int i=setCount[activeSet-1];
  if(i>=MAX_STEPS) return;
  int a=getSetBase(activeSet)+i*12;
  EEPROM.put(a,p1); EEPROM.put(a+2,p2);
  EEPROM.put(a+4,p3); EEPROM.put(a+6,p4);
  EEPROM.put(a+8,p5); EEPROM.put(a+10,p6);
  setCount[activeSet-1]++;
}

void runSet(int base,int cnt){
  for(int i=0;i<cnt;i++){
    int a,b,c,d,e,f;
    int x=base+i*12;
    EEPROM.get(x,a); EEPROM.get(x+2,b);
    EEPROM.get(x+4,c); EEPROM.get(x+6,d);
    EEPROM.get(x+8,e); EEPROM.get(x+10,f);
    moveAllSmooth(a,b,c,d,e,f);
  }
}

void loadHomeFromEEPROM(){
  EEPROM.get(HOME_ADDR,p1);
  if(p1==-1) return;
  EEPROM.get(HOME_ADDR+2,p2);
  EEPROM.get(HOME_ADDR+4,p3);
  EEPROM.get(HOME_ADDR+6,p4);
  EEPROM.get(HOME_ADDR+8,p5);
  EEPROM.get(HOME_ADDR+10,p6);
}

void autoHome(){ moveAllSmooth(p1,p2,p3,p4,p5,p6); }

/* ================= ROVER / AUGER ================= */
void executeRobot(){
  if(robotCmd=='F') moveForward();
  else if(robotCmd=='B') moveBackward();
  else if(robotCmd=='L') turnLeft();
  else if(robotCmd=='R') turnRight();
  else stopRobotMotors();
}

void executeAuger(){
  if(augerCmd=='U') augerUp();
  else if(augerCmd=='D') augerDown();
  else if(augerCmd=='G') augerRotate();
  else if(augerCmd=='Z') stopAugerMotor2();
  else if(augerCmd=='Y') stopAugerMotor1();
  else stopAugerMotors();
}

/* ---- motors /