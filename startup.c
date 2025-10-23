#include <stdlib.h>
#include <wiringPi.h>

// Número del pin
#define PIN_MODEL_SELECT 7

int main(int argc, char** argv) {
  // Configura wiringPi
  wiringPiSetup();

  pinMode(PIN_MODEL_SELECT, INPUT);

  if (digitalRead(PIN_MODEL_SELECT) == HIGH) {
    system("ros2 launch movbase2loc_navigation gazebo.py model:=omni");
  } else {
    system("ros2 launch movbase2loc_navigation gazebo.py model:=omni");
  }
}