// notes: pitch isn't correct (higher than i calculated it should be)

#include <math.h>
#include <Keypad.h>

const int WAVE_SAMPLES = 128;   // Number of points per wave cycle
uint8_t waveTable[WAVE_SAMPLES];
double pitch = 880;

enum WaveType { SINE, SQUARE, TRIANGLE, SAWTOOTH };
WaveType currentWave = SINE;    // Change this to change the wave shape


// keypad stuff
const int numRows = 4;
const int numCols = 4;

char keys[numRows][numCols] = {
  {'C', 'D', 'E', 'F'},
  {'G', 'A', 'B', 'c'},
  {'1', '2', '3', '4'},
  {'5', '6', '7', '8'}
};

byte rowPins[] = {8, 11, 10, 9}; 
byte colPins[] = {12, 13, 14, 15}; 

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, numRows, numCols);



void setup() {
  Serial.begin(9600);
  // Initialize GPIO 0 through 7 as Outputs
  for (int pin = 0; pin < 8; pin++) {
    pinMode(pin, OUTPUT);
  }
  
  generateTables();

}

void loop() {
  // keypad
  char key = keypad.getKey();
  if (key) {
    Serial.println(key);
    switch(key) {
      case 'C':
        pitch = 523.25;
        break;
      case 'D':
        pitch = 587.33;
        break;
      case 'E':
        pitch = 659.3;
        break;
      case 'F':
        pitch = 698.6;
        break;
      case 'G':
        pitch = 784;
        break;
      case 'A':
        pitch = 880;
        break;
      case 'B':
        pitch = 987.8;
        break;
      case 'c':
        pitch = 1046.5;
        break;
    }
    Serial.println(static_cast<int>(round(1000000.0/(WAVE_SAMPLES*pitch))));
  }


  // Rapidly dump the waveform data directly to the DIY resistor ladder
  for (int i = 0; i < WAVE_SAMPLES; i++) {
    
    // RP2040 direct register write:
    // This instantly sets GPIO 0 to 7 matching the 8 bits of waveTable[i]
    sio_hw->gpio_out = (sio_hw->gpio_out & ~0xFF) | waveTable[i];
    
    delayMicroseconds(static_cast<int>(round(1000000.0/(WAVE_SAMPLES*pitch)))); // Adjust this to change the frequency/pitch of the tone
  }
}

void generateTables() {
  for (int i = 0; i < WAVE_SAMPLES; i++) {
    switch (currentWave) {
      case SINE:
        // 8-bit resolution scales from 0 to 255
        waveTable[i] = (uint8_t)((sin(((float)i / WAVE_SAMPLES) * 2.0 * M_PI) + 1.0) * 127.5);
        break;
        
      case SQUARE:
        waveTable[i] = (i < WAVE_SAMPLES / 2) ? 255 : 0;
        break;
        
      case TRIANGLE:
        if (i < WAVE_SAMPLES / 2) {
          waveTable[i] = (uint8_t)((i * 2 * 255) / WAVE_SAMPLES);
        } else {
          waveTable[i] = (uint8_t)((2 * 255) - ((i * 2 * 255) / WAVE_SAMPLES));
        }
        break;
        
      case SAWTOOTH:
        waveTable[i] = (uint8_t)((i * 255) / WAVE_SAMPLES);
        break;
    }
  }
}