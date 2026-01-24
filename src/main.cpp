#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

int bytes_to_read = 0;
int servo_being_read = -1;
int servo_commanded_position = 0;
const int num_servos = 5;
unsigned long last_read = 0;

Adafruit_PWMServoDriver servos = Adafruit_PWMServoDriver();

void setup() {
    // put your setup code here, to run once:
    Serial.begin(115200);
    Serial.println("Hello World!");

    bytes_to_read = 0;
    servo_commanded_position = 0;
    servo_being_read = -1;

    // Setup I2C 
    servos.begin();
    servos.setOscillatorFrequency(27000000);
    servos.setPWMFreq(50);

    last_read = millis();
}

uint8_t send_I2C_cmd(int address, int value) {
    Wire.beginTransmission(address);  // Start transmission to the device
    Wire.write(value);  // Send data
    return Wire.endTransmission();  // End transmission
}

struct ServoCmd {
    int servo_id;
    int position;
};

bool process_input(ServoCmd& cmd) {
    if (servo_being_read != -1 && millis() - last_read > 1000) {
        Serial.printf("RESET\r\n");
        servo_being_read = -1;
    }

    if (Serial.available() == 0) return false;

    last_read = millis();

    
    if (servo_being_read == -1) {
        // read the incoming byte:
        int incomingByte = Serial.read() - '0';

        if (incomingByte >= num_servos) return false; // Invalid start code
        servo_being_read = incomingByte;
        bytes_to_read = 4;
        servo_commanded_position = 0;

        return false;
        
    } else {
        int next_byte = Serial.read() - '0';
        servo_commanded_position = (servo_commanded_position * 10) + next_byte;
        bytes_to_read--;
        if (bytes_to_read <= 0) {
            cmd.servo_id = servo_being_read;
            cmd.position = servo_commanded_position;
            
            servo_being_read = -1;
            return true;
        }

        return false;
    }
    
}

void loop() {
    // put your main code here, to run repeatedly:

    ServoCmd cmd;
    if (process_input(cmd)) {
        if (cmd.position < 600 || cmd.position > 2400) return;

        Serial.printf("Recieved command position %d for servo %d\r\n", cmd.position, cmd.servo_id);
        servos.writeMicroseconds(cmd.servo_id, cmd.position);
    }

    
}

