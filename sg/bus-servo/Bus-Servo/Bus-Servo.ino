//This example program is based on the SCServo library. For information about this library, 
//please refer to the file /bus-servo/SCServo/library.properties.

#include <SCServo.h>

SMS_STS st;

// the uart used to control servos.
// GPIO 18 - S_RXD, GPIO 19 - S_TXD, as default.
#define Servo_RXD 18
#define Servo_TXD 19

void setup()
{
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, Servo_RXD, Servo_TXD);
  st.pSerial = &Serial1;
  delay(1000);
}

void loop()
{
  st.WritePosEx(1, 4000, 3500, 50);//servo(ID1) speed=3500，acc=50，move to position=4000.
  delay(2000);
  
  st.WritePosEx(1, -2000, 2500, 50);//servo(ID1) speed=2500，acc=50，move to position=-2000.
  delay(2000);
}
