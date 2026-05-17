#define trigPin1 4 //Trig to Arduino pin 13
#define echoPin1 5 //Echo to Arduino pin 12
#define trigPin2 6 //Trig to Arduino pin 13
#define echoPin2 7 //Echo to Arduino pin 12
#define LEDPIN 8 //LED To flash when measurement is complete

int testMode = 0; //Set to 1 for project test, limits output to what is required. 0 results in a verbose output

//Tuning Parameters
int waitTime = 12000; //Time to wait for a reflection from ultrasonic sensor
int estDist = 0; //Initial yHat (distance estimate from filter)
float P = 5; // Initial Error Covariance
float Q = 0.001; //Proces Covariance
float R1 = 0.1; //Measurement Covariance, Sensor 1
float R2 = 0.5; //Measurement Covariance, Sensor 2
float FinishThresh = 0.01; //Threshold of error covariance to be considered "done"
int firstloop = 1;

//Sampling Parameters
int mainLoopTime = 75; //Time for each path through mainloop in ms

//Main State Machine States
enum Status {
  SAMPLING,
  FINISHED_PRINT,
  FINISHED
};
Status measStatus = SAMPLING; //Always start in sampling mode

//Final Result Variables
int measurementTime = 0;
float finalMeasurement = 0;
char printBuf[100];
char distString[7];

float filtDistance = 0; //Estimate output from filter

//Timing Variables
int Time1 = 0;
int Time2 = 0;

void setup() {
  Serial.begin (9600); //Serial communications at 9600 bps
  //Setup Ultrasonic Sensors
  pinMode(trigPin1, OUTPUT); //Set the trigPin as output
  pinMode(echoPin1, INPUT); //Set the echoPin as input
  pinMode(trigPin2, OUTPUT); //Set the trigPin as output
  pinMode(echoPin2, INPUT); //Set the echoPin as input
  //Setup LED
  pinMode(LEDPIN,OUTPUT);
  digitalWrite(LEDPIN,LOW); //Start Off
  //Record the start time
  Serial.println("START");
  Time1 = millis();
}

void loop() {
  switch(measStatus){
    case SAMPLING:
      unsigned long time1,time2;
      float  distance1,distance2;
      time1 = measureUltrasonic(trigPin1,echoPin1,waitTime); //Measure the reflection time from ultrasonic sensor1
      delay(mainLoopTime/2); //Place some time between the two sensor samples to reduce the impact of reflections from the other sensor
      time2 = measureUltrasonic(trigPin2,echoPin2,waitTime); //Measure the reflection time from ultrasonic sensor2
      distance1 = time2distance(time1,1);//Calculate Distance
      distance2 = time2distance(time2,2);//Calculate Distance
      if (firstloop){
        estDist = distance2;
        firstloop = 0;
      }
      filtDistance = kalman2D(distance1,distance2); //Perform Kalman filte
      

      if (P < FinishThresh) //CHeck if the completion critera have been met.
      {
        Time2 = millis();
        measurementTime = Time2-Time1;
        finalMeasurement = filtDistance;
        measStatus = FINISHED_PRINT;
        break;
      }
      //Prints data to the serial port as human-readable ASCII text.
      if(testMode){
        Serial.print(filtDistance,2);
        Serial.print(", ");
        Serial.print(P);
        Serial.println("");
      }
      else{
        Serial.print("MeasTime1:");
        Serial.print(time1);
        Serial.print(", MeasTime2:");
        Serial.print(time2);
        Serial.print(", Distance1:");
        Serial.print(distance1,2);
        Serial.print(", Distance2:");
        Serial.print(distance2,2);
        Serial.print(", Filtered Distance:");
        Serial.print(filtDistance,2);
        Serial.print(", P:");
        Serial.print(P);
        Serial.println("");
      }
      delay(mainLoopTime/2); //[Tune sampling time]
      
      break;
    case FINISHED_PRINT: //Print out results
      dtostrf(finalMeasurement, 7,2,distString);
      sprintf(printBuf,"Final Distance: %s mm, Time to measure: %i ms", distString, measurementTime);
      Serial.print(printBuf);
      measStatus = FINISHED;
      break;
    case FINISHED: //Flash LED
      //FLASH LED
      digitalWrite(LEDPIN,HIGH); //Turn LED ON when done
      delay(250);
      digitalWrite(LEDPIN,LOW);
      delay(250); 
      break;
  }
}

//2 sensor input kalman filter for a constant process model
float kalman2D(float dist1, float dist2)
{
  float K = 0; //Kalman Gain
  //Prediction
  estDist = estDist; //Assume Fixed Distance
  P = 1*P+Q; //Predicted Covariance

  //Correction Step 1
  K = P/(P+R1);
  estDist = estDist + K*(dist1-1*estDist); //yHat 1k
  P = (1-K)*P; //P1k

  //Correction Step 2
  K = P/(P+R2);
  estDist = estDist + K*(dist2-1*estDist); //yHat k
  P = (1-K)*P; //Pk  

  return estDist;
}

unsigned long measureUltrasonic(int trigPin, int echoPin, int waitTime1) {
  int time = 0;
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  time = pulseIn(echoPin, HIGH, waitTime1); // Arduino will wait waitTime microseconds for the echo pulse to be read. [Tune sampling time]
  return time;
}

//Return distance in mm from a given us pulse time measured from ultrasonic sensor
float time2distance(int time, int sensor) {
  if(sensor ==  1) //Calibration for sensor 1
    {return (0.173528*time-7.226828);}
  else if(sensor == 2) //Calib ration for sensor 2
    {return (0.174439*time-8.503998);}
}
