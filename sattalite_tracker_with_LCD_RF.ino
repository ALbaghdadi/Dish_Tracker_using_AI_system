#include <MPU9250_asukiaaa.h>
#include <QMC5883LCompass.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <TinyGPS++.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>
#include <MPU6050_light.h>


#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>


MPU6050 mpu(Wire);
unsigned long timer = 0;


static const int RXPin = 12, TXPin = 13;
static const uint32_t GPSBaud = 9600;

// Assign a Uniquej ID to the HMC5883 Compass Sensor
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);

// The TinyGPS++ object
TinyGPSPlus gps;

// The serial connection to the NEO-6m GPS module
SoftwareSerial ss(RXPin, TXPin);

LiquidCrystal_I2C lcd(0x27, 20, 4);  // شاشة 20x4 I2C
#define EEPROM_SP_ADDR 0
#define EEPROM_SPV_ADDR sizeof(double)



// Weights of machine learning model 
double Weight[2][2] = {
  {0.69101472, -0.42927826},
  {-0.78040082, -0.73997729} 
};
// bais of machine learning model
double bais[2] = {198.00946204, 106.54305632};// bais of machine learning model
// الإحداثيات الأولية
double latitude = 31.841753;
double longitude = 47.144439;
float best_pitch =0;
// تعريف X بشكل عالمي
double X[2] = {longitude, latitude};
// default heading and bearing
double Y_pred[2] = {216.33418117 , 46.07213874};

unsigned long lastTime, lastTime_V;
double Input, Output, Setpoint ,Input_V, Output_V, Setpoint_V;
double errSum=0, lastErr ,errSum_V=0, lastErr_V;
double kp,kp_V, ki,ki_V, kd,kd_V;


float lastHeading = 0;
float accumulatedHeading = 0;

const float sensitivity = 0.3;
const float voltageRef = 5.0;
const int adcMax = 1023;
const int numSamples = 10;
static float prev_xAccel = 0.0;

float xOffset = 0.0, yOffset = 0.0, zOffset = 0.0;
float pitch;
float initialPitch = 0.0;
unsigned long now;
double timeChange , error ,dErr;
long xSum = 0, ySum = 0, zSum = 0;

const int IN1 = 5;
const int IN2 = 6;
const int IN3 = 9;
const int IN4 = 10;
#define right_pot A0
#define left_pot  A1
#define hor_relay 3
#define ver_relay 2
#define RF_signal A3

#define Min 50
#define Max 200

int Speed = 0;
int Speed_dir =0;
int Speed_V = 0;
int Speed_dir_V =0;
int result;
int k=0;

float x_Offset = 0;
float y_Offset = 0;
float z_Offset = 0;
static float filteredHeading = 0;
const int no_Samples = 20;
float heading=0 , best_heading;
float lastAzimuth = 0;


float filteredSin = 0;
float filteredCos = 0;
float alpha = 0.1;  // كلما قلّ، زادت التصفية

int fact = 0;

float     old_min = 55;
float old_max = 42;
float new_min = -6.0;
float new_max = 72.0;
float db_max=0;
float rawAzimuth;

void saveSetpointsToEEPROM() {
   
  EEPROM.put(EEPROM_SP_ADDR, Setpoint);
  EEPROM.put(EEPROM_SPV_ADDR, Setpoint_V);
  Serial.println("Saved Set point");
}

void loadSetpointsFromEEPROM() {
  EEPROM.get(EEPROM_SP_ADDR, Setpoint);
  EEPROM.get(EEPROM_SPV_ADDR, Setpoint_V);
  // Setpoint = 80;
  Y_pred[0] = Setpoint ;
   Y_pred[1]= Setpoint_V;
  Serial.print("Setpoint=");Serial.print(Setpoint);
  Serial.print("Setpoint_V=");Serial.println(Setpoint_V);
  Serial.println("loaded SetPoint");
  
}

void displaySensorDetails(void)
{
  sensor_t sensor;
  mag.getSensor(&sensor);
  Serial.println("------------------------------------");
  Serial.print  ("Sensor:       "); Serial.println(sensor.name);
  Serial.print  ("Driver Ver:   "); Serial.println(sensor.version);
  Serial.print  ("Unique ID:    "); Serial.println(sensor.sensor_id);
  Serial.print  ("Max Value:    "); Serial.print(sensor.max_value); Serial.println(" uT");
  Serial.print  ("Min Value:    "); Serial.print(sensor.min_value); Serial.println(" uT");
  Serial.print  ("Resolution:   "); Serial.print(sensor.resolution); Serial.println(" uT");  
  Serial.println("------------------------------------");
  Serial.println("");
  delay(500);
}

void setup() {
  Serial.begin(115200);
  Serial.println("start");
  Wire.begin(); 
// (وضع مستمر, سرعة 200Hz, مدى 2G, oversample = 512)


  // بداية الاتصال مع GPS
  ss.begin(9600);  // اتصال GPS
  lcd.begin();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("   Smart Sat Dish  ");
  lcd.setCursor(0, 1);
  lcd.print("    Initializing   ");



  xOffset /= numSamples;
  yOffset /= numSamples;
  zOffset /= numSamples;

  pinMode(IN1,OUTPUT);
  pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT);
  pinMode(IN4,OUTPUT);
  Break1();  
  Break2();  

//  pinMode(right_pot,INPUT);
//  pinMode(left_pot ,INPUT);
  pinMode(hor_relay, OUTPUT);
  pinMode(ver_relay , OUTPUT);

  digitalWrite(hor_relay , LOW);
  digitalWrite(ver_relay , LOW);  

    byte status = mpu.begin();
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
 // while(status!=0){ } // stop everything if could not connect to MPU6050
  
  Serial.println(F("Calculating offsets, do not move MPU6050"));
  delay(1000);
 // mpu.calcOffsets(); // gyro and accelero
  Serial.println("Done!\n");

  SetTunings(75 , 0.001, -10.30); //  SetTunings(75 , 0.001, -10.30);

// Setpoint = 216.16;
  SetTunings_V(125 ,0.0000,-8.7);//125 ,0.0000079,-8.7);
//  Setpoint_V = 46.1; 

loadSetpointsFromEEPROM();  // هذا ينفذ قراءة القيم المحفوظة
    delay(1000);
    lcd.clear();

  //delay(10000);


  ss.begin(GPSBaud);

  Serial.println(F("Simple Test with TinyGPS++ and attached NEO-6M GPS module"));
  Serial.print(F("Testing TinyGPS++ library v. ")); Serial.println(TinyGPSPlus::libraryVersion());
  Serial.println();
  displaySensorDetails();



}
double lastStoredSP = Setpoint, lastStoredSPV = Setpoint_V;
int raw_rf;
float rf_voltage , rf_dBm,max_dbm=-30, inc=0,V_inc = 0;
float prev_vol =0;
int potValue ;


void loop() {


     get_compass();

     
  calculate_pitch();
   rf_dBm =  -45.833 * (analogRead(RF_signal) * 5.0 / 1023.0) + 18.333;





       if(Setpoint_V <15)
    {Setpoint_V =15;
      V_inc+=0;}
    if(Setpoint_V >70)
    {
    Setpoint_V = 70;
    V_inc+=0;}


         potValue = 1023-analogRead(right_pot);
         
       Serial.println(potValue);
        if (potValue < 300) {
          inc = map(potValue, 0, 300, -800, -10) / 1000.0;
          fact = 0;
        }
        else if (potValue > 900) {
          inc = map(potValue, 800, 1023, 10, 800) / 1000.0;
          fact = 0;
        }
        else {
          inc = 0.0;

        }
        
           potValue = 1023- analogRead(left_pot);
        if (potValue < 300) {
          V_inc = map(potValue, 0, 300, -500, -10) / 1000.0;
          fact = 0;
        }
        else if (potValue > 800) {
          V_inc = map(potValue, 723, 1023, 10, 500) / 1000.0;
          fact =0;
        }
        else {
          V_inc = 0.0;
        }

  

   
  Input_V = pitch ; 
  Compute_Vertical();

        Serial.print(" input_V = ");
    Serial.print(pitch);
    Serial.print(" Set point_V = ");
    Serial.print(Setpoint_V);
    Serial.print(" Differance = ");
    Serial.print(Setpoint_V-Input_V);
  Serial.print(" output_V = ");
    Serial.print(Speed_dir_V);
//    
//       if(Speed_dir_V >100 )//72.6 to 77.9
//     {// relay LOW
//        digitalWrite(ver_relay , LOW);
//     }
//     else  if(Speed_dir_V<-100)
//     {// relayHIGH
//      digitalWrite(ver_relay , LOW);
//
//     }
//     if(Setpoint_V <20);
//     Setpoint_V = 20;
//     if(Setpoint_V >60);
//     Setpoint_V = 60;


  if(pitch <60 && pitch >5)
  {
  if ( Speed_dir_V >0 )
   { 

    Backword(Speed_V);

   }
   else if(Speed_dir_V <0)
    {
    Forword(Speed_V);
    
    }
   else 
   {
    Break1();
    }
  }

  if(heading < 5 ) 
    heading = 5;
  else if (heading>250)
           heading = 250;
  if(Setpoint == 5 && heading >200)
    heading = 0;
  Input = heading;

  Compute();
    Serial.print(" heading = ");
  Serial.print(Input);
  Serial.print(" Set point = ");
  Serial.print(Setpoint);
  Serial.print(" Differance = ");
  Serial.print(Setpoint-Input);
  Serial.print(" output = ");
  Serial.println(Speed_dir);

  // عرض بيانات GPS على الشاشة
 // fact++;
// Serial.print(Speed );
// Serial.print(" vertical ");
// Serial.println(Speed_V);
  if( ((abs(Speed)<20 ) && (abs(Speed_V)<20)) || fact==0 )
  {  fact = 1;
     // عرض النتيجة في السطر الأول من شاشة LCD
  lcd.setCursor(0, 0);
  lcd.print("SignalStrength:");
  lcd.print(rf_dBm, 0);
  //lcd.print(" dBm"); // مسح الباقي إن وُجد
  
  while (ss.available() > 0)
  if(gps.encode(ss.read()))
  if (gps.location.isValid()) {
     latitude = gps.location.lat();
     longitude = gps.location.lng();
     X[0] = longitude;
     X[1] = latitude;
//    for (int i = 0; i < 2; i++) {
//    Y_pred[i] = bais[i];
//    for (int j = 0; j < 2; j++) {
//      Y_pred[i] += Weight[i][j] * X[j];}}
  }
    lcd.setCursor(0, 1);
    lcd.print("Lat:");
    lcd.print(latitude, 2);  // عرض خط العرض مع 6 أماكن عشرية
//
   lcd.setCursor(11, 1);
    lcd.print("Lng:");
    lcd.print(longitude, 2); // عرض خط الطول مع 6 أماكن عشرية
  

  // عرض بيانات pitch و heading على الشاشة
  lcd.setCursor(0, 2);
   lcd.print("EL:");
   lcd.print(pitch, 1);
   lcd.print(" ");

  lcd.setCursor(11, 2);
     lcd.print("Set:");
  lcd.print(Setpoint_V, 1);
     lcd.print(" ");
  lcd.setCursor(0, 3);
     lcd.print("AZ:");
  lcd.print(300- heading, 1);
       lcd.print(" ");

   lcd.setCursor(11, 3);
      lcd.print("Set:");
   lcd.print(300 - Setpoint,1);
 
   
  }  

   Serial.print("inc = ");
   Serial.println(V_inc);
//   Y_pred[0] = 216.33418117; 
//   Y_pred[1] = 46.07213874;
    Setpoint = Setpoint+inc;
    Setpoint_V = Setpoint_V - V_inc;


   if(Setpoint<5)
    {Setpoint = 5 ;}
   else if(Setpoint>250)
        Setpoint = 250;
        
 
    


 
    if (abs(Setpoint - lastStoredSP) > 0.01 || abs(Setpoint_V - lastStoredSPV) > 0.01) {
    saveSetpointsToEEPROM();
    lastStoredSP = Setpoint;
    lastStoredSPV = Setpoint_V;
  }
  
//   if (Speed_dir > 100)
//   {digitalWrite(hor_relay,HIGH);}
//   else if (Speed_dir  <-100)
//   {digitalWrite(hor_relay,LOW);}
   
  if (Speed_dir > 0) Left(Speed);
  else if(Speed_dir < 0) Right(Speed);
  else Break2();
}

//void calculate_pitch() {
//  const int numSamples = 50;
//  float xSum = 0.0;
//
//  for (int i = 0; i < numSamples; i++) {
//    xSum += analogRead(xPin);  // فقط محور X
//    delay(2);
//  }
//
//  float xRaw = xSum / numSamples;
//
//  // تحويل إلى فولت
//  float xVoltage = (xRaw / 1023.0) * voltageRef;
//
//  // تحويل إلى g (تسارع)
//  float xAccel = (xVoltage - 2.5) / sensitivity;
//
//  // فلتر منخفض التردد
//  static float filtered_xAccel = 0;
//  float alpha = 0.1;
//  filtered_xAccel = alpha * xAccel + (1 - alpha) * filtered_xAccel;
//
//  // تحويل إلى زاوية Pitch باستخدام تقريب خطي
//  pitch = (filtered_xAccel) * (180.0 / PI);  // بدقة أعلى
//
//  // إضافة إزاحة لتصحيح الزاوية حسب الوضع الطبيعي
//  pitch += 180;
//
//  // إعادة تعيين ضمن مجال جديد إن أردت (اختياري)
// // pitch = ((old_max - pitch) / (old_max - old_min)) * (new_max - new_min) + new_min;
//  pitch += 3.18;
//
//  // Serial.print("Pitch: "); Serial.println(pitch);
//}


void calculate_pitch() {
  mpu.update();
  
//  if((millis()-timer)>10){ // print data every 10ms
//  Serial.print("X : ");
//  Serial.print(mpu.getAngleX());
//  Serial.print("\tY : ");
//  Serial.print(mpu.getAngleY());
//  Serial.print("\tZ : ");
//  Serial.println(mpu.getAngleZ());
//  timer = millis();  
//  }

 pitch = 45-   mpu.getAngleY();
}


void Compute_Vertical() {
  now = millis();
  timeChange = (double)(now - lastTime_V);
  error = Setpoint_V - Input_V;
  errSum_V += (error * timeChange);
  dErr = (error - lastErr_V) / timeChange;
  Output_V = kp_V * error + ki_V * errSum + kd_V * dErr;
  lastErr_V = error;
  lastTime_V = now;
  Speed_dir_V = constrain(Output_V, -255, 255);
  Speed_V = abs(Speed_dir_V);
}

void SetTunings(double Kp, double Ki, double Kd) {
  kp = Kp;
  ki = Ki;
  kd = Kd;
}

void SetTunings_V(double Kp_V, double Ki_V, double Kd_V) {
  kp_V = Kp_V;
  ki_V = Ki_V;
  kd_V = Kd_V;
}

void Forword(int p) {
  analogWrite(IN1,p);
  digitalWrite(IN2,0);
}

void Backword(int p) {
  analogWrite(IN2,p);
  digitalWrite(IN1,0);
}

void Left(int p) {
  analogWrite(IN3,p);
  digitalWrite(IN4,0);
}

void Right(int p) {
  analogWrite(IN4,p);
  digitalWrite(IN3,0);
}

void Break1() {
  digitalWrite(IN1 , LOW);
  digitalWrite(IN2 , LOW);
}

void Break2() {
  digitalWrite(IN3 , LOW);
  digitalWrite(IN4 , LOW);
}






void get_compass() {

  /* Get a new sensor event */ 
  sensors_event_t event; 
  mag.getEvent(&event);
 
  /* Display the results (magnetic vector values are in micro-Tesla (uT)) */
//  Serial.print("X: "); Serial.print(event.magnetic.x); Serial.print("  ");
//  Serial.print("Y: "); Serial.print(event.magnetic.y); Serial.print("  ");
//  Serial.print("Z: "); Serial.print(event.magnetic.z); Serial.print("  ");Serial.println("uT");

  // Hold the module so that Z is pointing 'up' and you can measure the heading with x&y
  // Calculate heading when the magnetometer is level, then correct for signs of axis.
   heading = atan2(event.magnetic.y, event.magnetic.x);
  
  // Once you have your heading, you must then add your 'Declination Angle', which is the 'Error' of the magnetic field in your location.
  // Find yours here: http://www.magnetic-declination.com/
  // Mine is: -13* 2' W, which is ~13 Degrees, or (which we need) 0.22 radians
  // If you cannot find your Declination, comment out these two lines, your compass will be slightly off.
  float declinationAngle = 0.05;
  heading += declinationAngle;
  
  // Correct for when signs are reversed.
  if(heading < 0)
    heading += 2*PI;
    
  // Check for wrap due to addition of declination.
  if(heading > 2*PI)
    heading -= 2*PI;
   
  // Convert radians to degrees for readability.
   heading = heading * 180/M_PI; 
  
//  Serial.print("Heading (degrees): "); Serial.println(headingDegrees);

}










void Compute() {
  now = millis();
  timeChange = (double)(now - lastTime);
  error = Setpoint - Input;
  errSum += (error * timeChange);
  dErr = (error - lastErr) / timeChange;
  Output = kp * error + ki * errSum + kd * dErr;
  lastErr = error;
  lastTime = now;
  Speed_dir = constrain(Output, -255, 255);
  Speed = abs(Speed_dir);
}
