//#include "HX711.h";
#include <IRremote.hpp>
#include <LiquidCrystal.h>
const int rs = 12, en = 11, d4 = 5, d5 = 4, d6 = 3, d7 = 2;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);

#define IR_RECEIVE_PIN 6
int ledPin = 9;

void setup() {
  // put your setup code here, to run once:
  lcd.begin(16, 2);
  Serial.begin(9600);
  IrReceiver.begin(IR_RECEIVE_PIN, ENABLE_LED_FEEDBACK);
  Serial.println("IR receiver ready.");
  pinMode(9, OUTPUT);
}

void loop() {
  // put your main code here, to run repeatedly:
  // set the cursor to column 0, line 1
  // (note: line 1 is the second row, since counting begins with 0):
  //lcd.setCursor(0, 1);
  if (IrReceiver.decode()) {

    Serial.print("Protocol: ");
    Serial.println(getProtocolString(IrReceiver.decodedIRData.protocol));

    Serial.print("Address: 0x");
    Serial.println(IrReceiver.decodedIRData.address, HEX);

    Serial.print("Command: 0x");
    Serial.println(IrReceiver.decodedIRData.command, HEX);

    Serial.print("Raw data: 0x");
    Serial.println(IrReceiver.decodedIRData.decodedRawData, HEX);

    Serial.println();

    uint16_t command = IrReceiver.decodedIRData.command;
    // if(command ==){

    // }
    lcd.clear();
    lcd.print(command);
    if (command == 12) {
      digitalWrite(ledPin, HIGH);
    }if(command == 22){
      digitalWrite(ledPin, LOW);
    }

    IrReceiver.resume();
  }
}
