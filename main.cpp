#define IN1  4
#define IN2  5
#define HOL  3

int MaxSpeed = 130; // Максимальная скорость (0-255)
bool DirectionFlag = true; // Флаг направления для управления двигателем
const long ActionTime = 200; // Длительность двигательного действия (миллисекунды)
volatile uint32_t countHall=0;
uint32_t lastTimeMeasureHol=0,currentTimeMeasureHol=0,deltaTimeHol=0,lastTimePID=0,currentTimePID=0;
float currentRPM=0.0,valRPM=800.0,Ki=0.001,Kp=0.5,Kd=0.0,integral=0.0,pError=0.0;

enum DirMode{
  FORWARD=IN1,
  BACK=IN2,
};

int valDir=DirMode::FORWARD;

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(HOL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HOL),getValHall,RISING);
  lastTimeMeasureHol=millis();
  lastTimePID=millis();
}

void updateParametr()
{
  if(Serial.available()>0)
  {
    String inputMsg=Serial.readString();
    if(inputMsg.startsWith("F"))
    {
      digitalWrite(IN1, LOW);  
      digitalWrite(IN2, LOW); 
      valDir=DirMode::FORWARD;
    }
    if(inputMsg.startsWith("B"))
    {
      digitalWrite(IN1, LOW);  
      digitalWrite(IN2, LOW); 
      valDir=DirMode::BACK;
    }
    if(inputMsg.startsWith("R")) 
    {
      int getVal=inputMsg.substring(inputMsg.indexOf('=')+1).toInt();
      valRPM=getVal;
    }
    if(inputMsg.startsWith("Ki")) 
    {
      float i=inputMsg.substring(inputMsg.indexOf('=')+1).toFloat();
      Ki=i;
    }
    if(inputMsg.startsWith("Kp")) 
    {
      float p=inputMsg.substring(inputMsg.indexOf('=')+1).toFloat();
      Kp=p;
    }
    if(inputMsg.startsWith("Kd")) 
    {
      float d=inputMsg.substring(inputMsg.indexOf('=')+1).toFloat();
      Kd=d;
    }
    Serial.print("valDir-> ");Serial.print(valDir);Serial.print(" MaxSpeed-> ");Serial.print(MaxSpeed);Serial.print(" RPM-> ");Serial.print(valRPM);
    Serial.println();
  }
}

float computePID(float setpoint, float input)
{
  currentTimePID=millis();
  float dt=currentTimePID-lastTimePID;
  if(dt>=100.0)
  {
      dt/=1000.0;
      float error=setpoint-input;
      float derivative=(error-pError)/dt;
      pError=error;
      integral +=error*dt;
      lastTimePID=millis();
      integral = constrain(integral,-100,100);
      float pid=error * Kp + integral*Ki+derivative*Kd;
      Serial.print("Setpoint:"); Serial.print(setpoint); Serial.print(',');
      Serial.print("Current:"); Serial.println(currentRPM); //Serial.print(',');
      Serial.print("PWM:"); Serial.println(pid);
      return pid;
  }
  else 
    return 0.0;
}

void workMotor()
{
  float pidVal=computePID(valRPM,currentRPM);
  if(pidVal!=0.0)
  {
    MaxSpeed=constrain(pidVal,0,255);
  }
  analogWrite(valDir, MaxSpeed);  // Set forward motor pin to MaxSpeed
}

void workHol()
{
  if(countHall!=0)
  {
    currentTimeMeasureHol=millis();
    deltaTimeHol=currentTimeMeasureHol-lastTimeMeasureHol;
    if(deltaTimeHol>=1000)
    {
      noInterrupts();
      uint32_t actualValCount=countHall;
      countHall=0;
      interrupts();
      currentRPM = (float)(actualValCount * 60.0) / (float)(deltaTimeHol/1000.0);
      lastTimeMeasureHol=millis();
    }
  }
}

void loop() {
  updateParametr();
  workHol();
  workMotor();
}

void getValHall()
{
  countHall++;
}
