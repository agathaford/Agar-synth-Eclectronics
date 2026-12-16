// saw a thing in Mozzi library saying that using digitalWrite and digitalRead is slow and that we should read/write directly from register. not implemented here.

/*
  Blink
  Turns each LED on the AGAR board on for one second, then off, repeatedly.

  Turns an LED on for one second, then off for one second, repeatedly.

  Most Arduinos have an on-board LED you can control. On the UNO, MEGA and ZERO
  it is attached to digital pin 13, on MKR1000 on pin 6. LED_BUILTIN is set to
  the correct LED pin independent of which board is used.
  If you want to know what pin the on-board LED is connected to on your Arduino
  model, check the Technical Specs of your board at:
  https://docs.arduino.cc/hardware/

  modified 8 May 2014
  by Scott Fitzgerald
  modified 2 Sep 2016
  by Arturo Guadalupi
  modified 8 Sep 2016
  by Colby Newman

  This example code is in the public domain.

  https://docs.arduino.cc/built-in-examples/basics/Blink/
*/

int pico_yel = 25;
int rgb_r = 22;
int rgb_g = 23;
int rgb_b = 24;
int bar1 = 10;
int bar2 = 11;
int bar3 = 12;
int bar4 = 13;
int bar5 = 14;
int row1 = 19;
int row2 = 20;
int row3 = 21;


// the setup function runs once when you press reset or power the board
void setup() {
  // initialize digital pin LED_BUILTIN as an output.
  pinMode(pico_yel, OUTPUT);
  pinMode(rgb_r, OUTPUT);
  pinMode(rgb_g, OUTPUT);
  pinMode(rgb_b, OUTPUT);
  pinMode(bar1, OUTPUT);
  pinMode(bar2, OUTPUT);
  pinMode(bar3, OUTPUT);
  pinMode(bar4, OUTPUT);
  pinMode(bar5, OUTPUT);
  pinMode(row1, OUTPUT);
  pinMode(row2, OUTPUT);
  pinMode(row3, OUTPUT);
}

// the loop function runs over and over again forever
void loop() {
  digitalWrite(pico_yel, HIGH);  // change state of the LED by setting the pin to the HIGH voltage level
  delay(300);                      // wait for a second
  digitalWrite(pico_yel, LOW);   // change state of the LED by setting the pin to the LOW voltage level
  delay(300); 
  digitalWrite(rgb_r, HIGH);  // change state of the LED by setting the pin to the HIGH voltage level
  delay(300);                      // wait for a second
  digitalWrite(rgb_r, LOW);   // change state of the LED by setting the pin to the LOW voltage level
  delay(300);                      // wait for a second
  digitalWrite(rgb_g, HIGH);
  delay(300);
  digitalWrite(rgb_g, LOW);
  delay(300);
  digitalWrite(rgb_b, HIGH);
  delay(300);
  digitalWrite(rgb_b, LOW);
  delay(300);
  digitalWrite(bar1, HIGH);
  delay(300);
  digitalWrite(bar1, LOW);
  delay(300);
  digitalWrite(bar2, HIGH);
  delay(300);
  digitalWrite(bar2, LOW);
  delay(300);
  digitalWrite(bar3, HIGH);
  delay(300);
  digitalWrite(bar3, LOW);
  delay(300);
  digitalWrite(bar4, HIGH);
  delay(300);
  digitalWrite(bar4, LOW);
  delay(300);
  digitalWrite(bar5, HIGH);
  delay(300);
  digitalWrite(bar5, LOW);
  delay(300);
  digitalWrite(row1, HIGH);
  delay(300);
  digitalWrite(row1, LOW);
  delay(300);
  digitalWrite(row2, HIGH);
  delay(300);
  digitalWrite(row2, LOW);
  delay(300);
  digitalWrite(row3, HIGH);
  delay(300);
  digitalWrite(row3, LOW);
  delay(300);
}
