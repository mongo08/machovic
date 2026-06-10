#define HOL  3
#define IN1  4
#define IN2  5
#define EN   6

int MaxSpeed = 0; // Максимальная скорость (0-255)
bool DirectionFlag = true; // Флаг направления для управления двигателем
const long ActionTime = 200; // Длительность двигательного действия (миллисекунды)
volatile uint32_t countHall=0;
uint32_t lastTimeMeasureHol=0,currentTimeMeasureHol=0,deltaTimeHol=0,lastTimePID=0,currentTimePID=0;
float currentRPM=0.0,valRPM=0.0,Ki=0.3,Kp=0.5,Kd=0.0,integral=0.0,pError=0.0;
volatile unsigned long lastPulseTime = 0;
volatile unsigned long pulsePeriod = 0;
volatile bool newPulse = false;
bool invert=false;

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(EN, OUTPUT);
  
  pinMode(HOL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HOL),getValHall,RISING);
  lastTimeMeasureHol=millis();
  lastTimePID=millis();
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(EN,MaxSpeed);
}

void updateParametr()
{
  if(Serial.available()>0)
  {
    String inputMsg=Serial.readString();
    if(inputMsg.startsWith("A"))
    {
      Serial.println(valRPM);
      delay(100);
    }
    if(inputMsg.startsWith("T"))
    {
      invert=true;
    }
    if(inputMsg.startsWith("R")) 
    {
      int getVal=inputMsg.substring(inputMsg.indexOf('=')+1).toInt();
      valRPM=abs(getVal);
      if(getVal<0)
      {
        digitalWrite(IN1, LOW);  
        digitalWrite(IN2, LOW);
        delay(500); 
        if(!invert)
        {
          digitalWrite(IN1, LOW);
          digitalWrite(IN2, HIGH);
        }
        else
        {
          digitalWrite(IN1, HIGH);
          digitalWrite(IN2, LOW);
        }
      }
      else 
      {
        digitalWrite(IN1, LOW);  
        digitalWrite(IN2, LOW); 
        delay(500); 
        if(!invert)
        {
          digitalWrite(IN1, HIGH);
          digitalWrite(IN2, LOW);
        }
        else
        {
          digitalWrite(IN1, LOW);
          digitalWrite(IN2, HIGH);
        }
        
      }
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
    Serial.print(" MaxSpeed-> ");Serial.print(MaxSpeed);Serial.print(" RPM-> ");Serial.print(valRPM);
    Serial.println();
  }
}

float computePID(float setpoint, float input)
{
  currentTimePID=millis();
  float dt=currentTimePID-lastTimePID;
  if(dt>=50.0)
  {
      dt/=1000.0;
      float error=setpoint-input;
      float derivative=(error-pError)/dt;
      pError=error;
      integral +=error*dt;
      lastTimePID=millis();
      integral = constrain(integral,-255,255);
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
  analogWrite(EN, MaxSpeed);
}

void workHol()
{
  if (newPulse) {
    noInterrupts();
    unsigned long period = pulsePeriod;
    newPulse = false;
    interrupts();
    if (period > 0) {
      currentRPM = 60000000.0 / period;  // 1 импульс = 1 оборот
    }
  }
  if (micros() - lastPulseTime > 500000) {  // 0.5 сек без импульсов → 0
    currentRPM = 0;
  }
}

void loop() {
  
  updateParametr();
  workHol();
  workMotor();
}

void getValHall()
{
  unsigned long now = micros();
  if (now - lastPulseTime > 500) {  // защита от дребезга 500 мкс
    pulsePeriod = now - lastPulseTime;
    lastPulseTime = now;
    newPulse = true;
  }
}
