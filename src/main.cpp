#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver servos = Adafruit_PWMServoDriver();

typedef struct ArmPosition {
    int shoulder, elbow, turntable;

    void copy(const ArmPosition& other) {
        this->shoulder = other.shoulder;
        this->elbow = other.elbow;
        this->turntable = other.turntable;
    }

    void set(int shoulder, int elbow, int turntable) {
        this->shoulder = shoulder;
        this->elbow = elbow;
        this->turntable = turntable;
    }
} arm_position_t;


class Arm {
private:
    float get_move_duration(const arm_position_t& x, const arm_position_t& y) {
        int max_move = max(max(abs(x.shoulder - y.shoulder), abs(x.elbow - y.elbow)), abs(x.turntable - y.turntable));

        // Fix move speeed at 350 ticks per second
        return max_move / 350;
    }

    arm_position_t original;
    arm_position_t target;
    arm_position_t last_command_pos;
    long start_time;

    int shoulder_id, elbow_id, turntable_id;

public:
    Arm(int shoulder_id, int elbow_id, int turntable_id) {
        original.set(1500, 1500, 1500);
        target.set(1500, 1500, 1500);
        last_command_pos.set(1500, 1500, 1500);
        start_time = millis() - 1000;

        this->shoulder_id = shoulder_id;
        this->elbow_id = elbow_id;
        this->turntable_id = turntable_id;
    }

    void set_target(int shoulder, int elbow, int turntable) {
        original.copy(last_command_pos);
        target.set(shoulder, elbow, turntable);
        start_time = millis();
    }

    void update() {
        float elapsed_time = ((float)(millis() - start_time)) / 1000.0;
        float duration = get_move_duration(original, target);
        if (elapsed_time > duration) elapsed_time = duration; 

        float progress;
        if (duration > 0.01) {
            progress = elapsed_time / duration;
        } else {
            progress = 1;
        }
        
        last_command_pos.set(
            round((target.shoulder - original.shoulder) * progress + original.shoulder),
            round((target.elbow - original.elbow) * progress + original.elbow),
            round((target.turntable - original.turntable) * progress + original.turntable)
        );
            
        servos.writeMicroseconds(elbow_id, last_command_pos.elbow);
        servos.writeMicroseconds(shoulder_id, last_command_pos.shoulder);
        servos.writeMicroseconds(turntable_id, last_command_pos.turntable);

        Serial.printf("CMD: %d %d %d\r\n", last_command_pos.elbow, last_command_pos.shoulder, last_command_pos.turntable);
    }
};

Arm black_arm(1, 2, 0);
Arm white_arm(5, 6, 4);

void update() {
    black_arm.update();
    white_arm.update();

    delay(20);
}

void d_update(int ms) {
    unsigned long et = ms + millis();

    while (millis() < et) {
        update();
        delay(20);
    }
}

void setup() {
    Serial.begin(115200);
    Serial.println("Hello World!");

    // Setup I2C 
    servos.begin();
    servos.setOscillatorFrequency(27000000);
    servos.setPWMFreq(50);

    Serial.println("Starting");

    black_arm.update();
    white_arm.update();

    d_update(2000);

    black_arm.set_target(2000, 1350, 1500);
    white_arm.set_target(2000, 1350, 1500);

    d_update(3000);

    black_arm.set_target(1500, 1500, 1500);
    white_arm.set_target(1500, 1500, 1500);

    d_update(7000);
}

void loop() {
    update();
    delay(20);
}

