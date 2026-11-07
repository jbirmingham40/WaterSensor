# WaterSesnor

// Make sure to program with the processor set to the 3.3V 8 MHz version
// Cable to sensor - Brown is GND and Red/Orange is VCC
// Baud rate is 9600 to debug

Radio - 
* Red - 10
* Orange - 11
* Yellow - 12
* Green - 13
* Brown - 3
* Blue - 2
* White - Positive Rail
* Purple - Ground Rail



Sensor - 
* Red - Positive Rail
* Black - Ground Rail
* Yellow - 7
* White - 6

Uploading using the FT232R USB UART programmer

FT232R  Pro Mini
DTR     DTR (first pin on the programmer header)
RX      RX0 (second pin on the side closest to DTR)
TX      TX0 (first pin on the side closest to DTR)
VCC     VCC (fourth pin on the side farthest to DTR)
CTS     not used
GND     GND (second pin on the side farthest to DTR)
