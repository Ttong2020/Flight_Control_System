#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <ESP32Servo.h>
#include <TinyGPS++.h>
#include <Wire.h>
#include <SparkFun_BMI270_Arduino_Library.h>
#include <MadgwickAHRS.h>
#include <cmath>
#include <esp_task_wdt.h>
#include <map>
#include <array>

// Data transmission
const uint8_t ground_esp32_mac_address[6] = {0x20, 0x9B, 0xA9, 0x67, 0xC7, 0x74};
uint32_t previous_time_received_packet_in_ms = 0;
const uint16_t max_safe_timeout_in_ms = 500;//changed
uint32_t previous_time_sent_flight_data_packet_in_ms = 0;
const uint16_t time_delay_between_sending_flight_data_packet_in_ms = 200;

// Serialisation & Deserialisation
// {value to multiply, value to add, number of possible value, new value}.
std::map<std::string, std::array<int32_t, 4>> decode_config_map = {{"aileron_servo_angle", {1, 60, 61, 90}}, // new_aileron_servo_angle
                                                                   {"elevator_servo_angle", {1, 45, 91, 90}}, // new_elevator_servo_angle
                                                                   {"rudder_servo_angle", {1, 30, 121, 90}}, // new_rudder_servo_angle
                                                                   {"motor_front_throttle", {1, 0, 181, 0}}, // new_throttle_servo_angle
                                                                            {"airspeed", {1, 0, 101, 0}}, // new_target/measured_airspeed
                                                                            {"altitude", {1, 0, 601, 0}}, // new_target/measured_altitude
                                                                            {"heading", {1, 0, 361, 0}}, // new_target/measured_heading
                                                                            {"roll_angle", {1, -180, 361, 0}}, // new_measured_roll_angle
                                                                            {"pitch_angle", {1, -180, 361, 0}}, // new_measured_pitch_angle
                                                                            {"vertical_speed", {1, -600, 1201, 0}}, //new_measured_vertical_speed
                                                                            {"signal_quality_score", {1, 0, 11, 0}} // new_measured_signal_quality_score
                                                                           };
const std::array<std::string, 7> parameter_ground_to_glider = {"aileron_servo_angle", "elevator_servo_angle", "rudder_servo_angle", "motor_front_throttle", "airspeed", "altitude", "heading"};
const std::array<std::string, 7> parameter_glider_to_ground = {"airspeed", "altitude", "heading", "roll_angle", "pitch_angle", "vertical_speed", "signal_quality_score"};
const uint8_t byte_ground_to_glider = 8;
const uint8_t byte_glider_to_ground = 8;

uint8_t message_to_send_in_byte_array[8];

// Autopilot & VTOL
bool is_airspeed_autopilot = false;
bool is_altitude_autopilot = false;
bool is_heading_autopilot = false;
bool is_autopilot_engaged = false;
const float time_delay_between_cycle_in_s = 0.05;
uint16_t wind_direction_degrees;
uint8_t wind_speed_km_per_hour;
uint8_t minimum_airspeed_before_autopilot_disengage;
const uint32_t time_delay_between_autopilot_update_in_us = 10000;
uint32_t previous_time_updated_autopilot_in_us = 0;
// {kp, ki, kd, sum of past integrals, previous error, target value, measured value}.
std::map<std::string, std::array<float, 7>> pid_config_map = {{"airspeed", {1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},//auto airspeed
                                                              {"altitude", {1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},//auto altitude
                                                              {"heading", {1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},//auto heading
                                                              {"roll_angle", {1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},//vtol: roll angle
                                                              {"pitch_angle", {1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},//vtol: pitch angle
                                                              {"yaw_angle", {1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},//vtol: yaw angle
                                                              {"vertical_speed", {1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f}} //vtol: vertical speed
                                                             };
const uint8_t imu_filter_loop_frequency_in_hz = 100;
const uint32_t time_delay_between_imu_update_in_us = 1000000 / imu_filter_loop_frequency_in_hz;
uint32_t previous_time_updated_imu_in_us = 0;
bool is_vtol_up = false;
bool is_vtol_down = false;
bool is_vtol_hover = false;
const float target_vertical_speed_in_mps = 0.1;
float measured_vertical_speed_in_mps = 0;
uint16_t min_front_throttle_for_hover = 0;//change
uint16_t min_rear_throttle_for_hover = 0;//change
uint8_t i2c_address;//add address
uint16_t user_throttle_vtol_contribution = 0;
uint8_t new_motor_front_left_servo_angle;
uint8_t new_motor_front_right_servo_angle;
uint32_t previous_time_making_motor_front_servo_horizontal_in_ms = 0;
uint16_t time_delay_between_making_motor_front_servo_horizontal_in_ms = 500;

// Pin allocation
const uint8_t aileron_servo_pin = 14;
const uint8_t elevator_servo_pin = 27;
const int8_t rudder_servo_pin = 26;
const uint8_t motor_front_left_servo_pin = 18;
const uint8_t motor_front_right_servo_pin = 19;
const uint8_t motor_front_left_throttle_pin = 25;
const uint8_t motor_front_right_throttle_pin = 33;
const uint8_t motor_back_centre_throttle_pin = 32;
const uint8_t gps_uart2_rx_pin = 16;
const uint8_t gps_uart2_tx_pin = 17;
const uint8_t imu_I2C_SDA = 21;
const uint8_t imu_I2C_SCL = 22;

// Declaring peripherals.
Servo aileron_servo, elevator_servo, rudder_servo, motor_front_left_servo, motor_front_right_servo, motor_front_left_throttle, motor_front_right_throttle, motor_back_centre_throttle;
TinyGPSPlus gps;
BMI270 imu;
Madgwick imu_filter;
HardwareSerial gps_serial(2);


void fill_measured_flight_data() {
    imu.getSensorData();
    imu_filter.updateIMU(imu.data.gyroX, imu.data.gyroY, imu.data.gyroZ, imu.data.accelX, imu.data.accelY, imu.data.accelZ);
    while (gps_serial.available() > 0) {
        gps.encode(gps_serial.read());
    }
    
    // Need fixing: if (gps.location.isValid()) returns false, then program resumes and pid controller loop uses wrong measured value.
    if (gps.location.isValid()) {
        pid_config_map["airspeed"][6] = decode_config_map["airspeed"][3] = gps.speed.kmph() - wind_speed_km_per_hour * cos((wind_direction_degrees - gps.course.deg()) * (PI / 180));
        pid_config_map["altitude"][6] = decode_config_map["altitude"][3] = gps.altitude.feet();
        if (is_vtol_up == false && is_vtol_down == false && is_vtol_hover == false) {
            pid_config_map["heading"][6] = decode_config_map["heading"][3] = gps.course.deg();
        } else {
            pid_config_map["heading"][6] = decode_config_map["heading"][3] = imu_filter.getYaw() + 180;
        }
    }
    pid_config_map["roll_angle"][6] = decode_config_map["roll_angle"][3] = imu_filter.getRoll();
    pid_config_map["pitch_angle"][6] = decode_config_map["pitch_angle"][3] = imu_filter.getPitch();
    float measured_gravity_in_z_axis = cos(imu_filter.getRollRadians()) * cos(imu_filter.getPitchRadians());
    float measured_vertical_acceleration = imu.data.accelZ - measured_gravity_in_z_axis;
    //v = u + at
    measured_vertical_speed_in_mps = measured_vertical_speed_in_mps + (measured_vertical_acceleration * 9.81) * ((float) time_delay_between_imu_update_in_us / 1000000);
    pid_config_map["vertical_speed"][6] = measured_vertical_speed_in_mps;
}

// Proportional Integral Derivative (PID) Controller loop to enable autopilot parameters to reach target value as quickly and as less overshooting as possible (critically damped).
float pid_controller(std::string parameter, float dt_seconds) {
    float current_error = pid_config_map[parameter][5] - pid_config_map[parameter][6];
    float proportional_contribution = pid_config_map[parameter][0] * current_error;
    float integral_contribution = pid_config_map[parameter][1] * (pid_config_map[parameter][3] + (current_error * dt_seconds));
    float derivative_contribution = pid_config_map[parameter][2] * ((current_error - pid_config_map[parameter][4]) / dt_seconds);
    float output_control = proportional_contribution + integral_contribution + derivative_contribution;
    pid_config_map[parameter][3] = integral_contribution;
    pid_config_map[parameter][4] = current_error;

    return(output_control);
}

void vtol(uint8_t vtol_mode) {
    fill_measured_flight_data();

    if (vtol_mode == 0) {
        pid_config_map["vertical_speed"][5] = 0;
    } else if (vtol_mode == 1) {
        pid_config_map["vertical_speed"][5] = target_vertical_speed_in_mps;
    } else if (vtol_mode == 2) {
        pid_config_map["vertical_speed"][5] = -(target_vertical_speed_in_mps);
    }

    float pid_roll_angle_output = pid_controller("roll_angle", time_delay_between_imu_update_in_us / 1000000);
    float pid_pitch_angle_output = pid_controller("pitch_angle", time_delay_between_imu_update_in_us / 1000000);
    float pid_yaw_angle_output = pid_controller("yaw_angle", time_delay_between_imu_update_in_us / 1000000);
    float pid_vertical_speed_output = pid_controller("vertical_speed", time_delay_between_imu_update_in_us / 1000000);
    if (vtol_mode == 0) {
        motor_front_left_throttle.writeMicroseconds(constrain(round(min_front_throttle_for_hover + pid_roll_angle_output + pid_vertical_speed_output + user_throttle_vtol_contribution) + 1000, 1000, 2000));
        motor_front_right_throttle.writeMicroseconds(constrain(round(min_front_throttle_for_hover - pid_roll_angle_output + pid_vertical_speed_output + user_throttle_vtol_contribution) + 1000, 1000, 2000));
        motor_front_left_servo.write(constrain(round(90 + pid_yaw_angle_output + pid_vertical_speed_output), 0, 135));
        motor_front_right_servo.write(constrain(round(90 - pid_yaw_angle_output + pid_vertical_speed_output), 0, 135));
    } else {
        new_motor_front_left_servo_angle = round(90 + pid_yaw_angle_output);
        new_motor_front_right_servo_angle = round(90 - pid_yaw_angle_output);
        motor_front_left_throttle.writeMicroseconds(constrain(round(min_front_throttle_for_hover + pid_roll_angle_output + pid_vertical_speed_output) + 1000, 1000, 2000));
        motor_front_right_throttle.writeMicroseconds(constrain(round(min_front_throttle_for_hover - pid_roll_angle_output + pid_vertical_speed_output) + 1000, 1000, 2000));
        motor_front_left_servo.write(constrain(new_motor_front_left_servo_angle, 0, 135));
        motor_front_right_servo.write(constrain(new_motor_front_right_servo_angle, 0, 135));
    }
    motor_back_centre_throttle.writeMicroseconds(constrain(round(min_rear_throttle_for_hover + pid_pitch_angle_output) + 1000, 1000, 2000));
}

void vtol_to_flight_transition() {

}

void autopilot() {
    fill_measured_flight_data();

    is_autopilot_engaged = false;
    if (imu_filter.getRoll() <= 40 && imu_filter.getRoll() >= -40 && imu_filter.getPitch() <= 40 && imu_filter.getPitch() >= -40 && decode_config_map["altitude"][3] < 250 && decode_config_map["vertical_speed"][3] <= 300 && decode_config_map["vertical_speed"][3] >= -300 && decode_config_map["signal_quality_score"][3] >= 4) {
        if (is_airspeed_autopilot == true) {
            pid_config_map["airspeed"][5] = decode_config_map["airspeed"][3];
            decode_config_map["motor_front_throttle"][3] = pid_controller("airspeed", time_delay_between_cycle_in_s);
            is_autopilot_engaged = true;
        }
        if (is_altitude_autopilot == true) {
            if (imu_filter.getPitch() <= 30 && imu_filter.getPitch() >= -30) {
                pid_config_map["altitude"][5] = decode_config_map["altitude"][3];
                decode_config_map["elevator_servo_angle"][3] = pid_controller("altitude", time_delay_between_cycle_in_s) + 90;
            } else {
                decode_config_map["elevator_servo_angle"][3] = 90;
            }
            is_autopilot_engaged = true;
        }
        if (is_heading_autopilot == true) {
            if (imu_filter.getRoll() <= 30 && imu_filter.getRoll() >= -30) {
                pid_config_map["heading"][5] = decode_config_map["heading"][3];
                decode_config_map["aileron_servo_angle"][3] = pid_controller("heading", time_delay_between_cycle_in_s) + 90;
            } else {
                decode_config_map["aileron_servo_angle"][3] = 90;
            }
            is_autopilot_engaged = true;
        }

        aileron_servo.write(constrain(decode_config_map["aileron_servo_angle"][3], 70, 110));
        elevator_servo.write(constrain(decode_config_map["elevator_servo_angle"][3], 45, 135));
        rudder_servo.write(constrain(decode_config_map["rudder_servo_angle"][3], 30, 150));
        motor_front_left_throttle.writeMicroseconds(constrain(decode_config_map["motor_front_throttle"][3] + 1000, 1000, 2000));
        motor_front_right_throttle.writeMicroseconds(constrain(decode_config_map["motor_front_throttle"][3] + 1000, 1000, 2000));
    }
}

void encode_send_message_to_ground() {
    for (uint8_t i = 0; i < parameter_glider_to_ground.size(); i++) {
        decode_config_map[parameter_glider_to_ground[i]][3] = constrain((int32_t) round((float) (decode_config_map[parameter_glider_to_ground[i]][3] - decode_config_map[parameter_glider_to_ground[i]][1]) / (float) decode_config_map[parameter_glider_to_ground[i]][0]), 0, decode_config_map[parameter_glider_to_ground[i]][2] - 1);
    }

    uint64_t total_value_to_send_base_256 = 0;
    uint64_t multiplication_of_number_of_possible_combination = 1;
    for (uint8_t i = 0; i < parameter_glider_to_ground.size(); i++) {
        total_value_to_send_base_256 = total_value_to_send_base_256 + decode_config_map[parameter_glider_to_ground[i]][3] * multiplication_of_number_of_possible_combination;
        multiplication_of_number_of_possible_combination = multiplication_of_number_of_possible_combination * (uint64_t) decode_config_map[parameter_glider_to_ground[i]][2];
    }

    total_value_to_send_base_256 = (total_value_to_send_base_256 << 4) | ((is_autopilot_engaged ? 1 : 0) << 3) | ((is_vtol_hover ? 1 : 0) << 2) | ((is_vtol_up ? 1 : 0) << 1) | ((is_vtol_down ? 1 : 0) << 0);

    for (uint8_t i = 0; i < byte_glider_to_ground; i++) {
        message_to_send_in_byte_array[i] = (total_value_to_send_base_256 >> (8 * i)) & 0xFF;
    }
    
    esp_now_send(ground_esp32_mac_address, message_to_send_in_byte_array, sizeof(message_to_send_in_byte_array));
}

// Function to decode message from incoming message, and execute them through servos/motor.
void decode_execute_message_from_ground(const uint8_t* ground_esp32_mac_address, const uint8_t* incoming_message, int len) {
    if (len == byte_ground_to_glider) {
        previous_time_received_packet_in_ms = millis();

        uint64_t total_value_received_base_256 = 0;
        for (uint8_t i = 0; i < byte_ground_to_glider; i++) {
            uint64_t value_at_byte_index_i = incoming_message[i];
            total_value_received_base_256 = total_value_received_base_256 + (value_at_byte_index_i << (8 * i));
        }

        is_airspeed_autopilot = (total_value_received_base_256 >> 5) & 0x01;
        is_altitude_autopilot = (total_value_received_base_256 >> 4) & 0x01;
        is_heading_autopilot = (total_value_received_base_256 >> 3) & 0x01;
        is_vtol_hover = (total_value_received_base_256 >> 2) & 0x01;
        is_vtol_up = (total_value_received_base_256 >> 1) & 0x01;
        is_vtol_down = (total_value_received_base_256 >> 0) & 0x01;
        total_value_received_base_256 = total_value_received_base_256 >> 6;
        
        uint64_t multiplication_of_number_of_possible_value = 1;
        for (uint8_t i = 0; i < parameter_ground_to_glider.size(); i++) {
            int16_t value_sent_at_index_i = (total_value_received_base_256 / multiplication_of_number_of_possible_value) % decode_config_map[parameter_ground_to_glider[i]][2];
            decode_config_map[parameter_ground_to_glider[i]][3] = value_sent_at_index_i * decode_config_map[parameter_ground_to_glider[i]][0] + decode_config_map[parameter_ground_to_glider[i]][1];
            multiplication_of_number_of_possible_value = multiplication_of_number_of_possible_value * (uint64_t) decode_config_map[parameter_ground_to_glider[i]][2];
        }

        user_throttle_vtol_contribution = (1000 - (float) min_front_throttle_for_hover) * ((float) decode_config_map["motor_front_throttle"][3] / 180);

        if (is_autopilot_engaged == false && is_airspeed_autopilot == false && is_altitude_autopilot == false && is_heading_autopilot == false && is_vtol_hover == false && is_vtol_up == false && is_vtol_down == false) {
            aileron_servo.write(constrain(decode_config_map["aileron_servo_angle"][3], 70, 110));
            elevator_servo.write(constrain(decode_config_map["elevator_servo_angle"][3], 45, 135));
            rudder_servo.write(constrain(decode_config_map["rudder_servo_angle"][3], 30, 150));
            motor_front_left_throttle.writeMicroseconds(constrain(((float) decode_config_map["motor_front_throttle"][3] / 180) * 1000 + 1000, 1000, 2000));
            motor_front_right_throttle.writeMicroseconds(constrain(((float) decode_config_map["motor_front_throttle"][3] / 180) * 1000 + 1000, 1000, 2000));
        }

        if (millis() - previous_time_sent_flight_data_packet_in_ms >= time_delay_between_sending_flight_data_packet_in_ms) {
            previous_time_sent_flight_data_packet_in_ms = millis();
            fill_measured_flight_data();
            encode_send_message_to_ground();
        }
    }
}

void peripherals_setup() {
    aileron_servo.setPeriodHertz(50);
    aileron_servo.attach(aileron_servo_pin, 500, 2400);
    aileron_servo.write(90);

    elevator_servo.setPeriodHertz(50);
    elevator_servo.attach(elevator_servo_pin, 500, 2400);
    elevator_servo.write(90);

    rudder_servo.setPeriodHertz(50);
    rudder_servo.attach(rudder_servo_pin, 500, 2400);
    rudder_servo.write(90);

    motor_front_left_servo.setPeriodHertz(50);
    motor_front_left_servo.attach(motor_front_left_servo_pin, 500, 2400);
    motor_front_left_servo.write(90);

    motor_front_right_servo.setPeriodHertz(50);
    motor_front_right_servo.attach(motor_front_right_servo_pin, 500, 2400);
    motor_front_right_servo.write(90);

    motor_front_left_throttle.setPeriodHertz(imu_filter_loop_frequency_in_hz);
    motor_front_left_throttle.attach(motor_front_left_throttle_pin, 1000, 2000);
    motor_front_left_throttle.writeMicroseconds(1000);

    motor_front_right_throttle.setPeriodHertz(imu_filter_loop_frequency_in_hz);
    motor_front_right_throttle.attach(motor_front_right_throttle_pin, 1000, 2000);
    motor_front_right_throttle.writeMicroseconds(1000);

    motor_back_centre_throttle.setPeriodHertz(imu_filter_loop_frequency_in_hz);
    motor_back_centre_throttle.attach(motor_back_centre_throttle_pin, 1000, 2000);
    motor_back_centre_throttle.writeMicroseconds(1000);

    gps_serial.begin(9600, SERIAL_8N1, gps_uart2_rx_pin, gps_uart2_tx_pin);
    Wire.begin(21, 22);
    Wire.setClock(400000);

    while (imu.beginI2C(i2c_address) != BMI2_OK) {
        delay(500);
    }

    imu_filter.begin(imu_filter_loop_frequency_in_hz);
}

// This function runs first. It configures the serial monitor, servos, motor, ESP32-NOW Long Range Protocol. It tells ESP-NOW to call the function 'decode_execute_message_from_ground_esp32' whenever a message is received.
void setup() {
    Serial.begin(115200);
    peripherals_setup();

    esp_task_wdt_init(1, true);
    esp_task_wdt_add(NULL);

    WiFi.mode(WIFI_STA);
    while (esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR) != ESP_OK) {
        delay(500);
    }

    while (esp_now_init() != ESP_OK) {
        delay(500);
    }

    esp_now_register_recv_cb(decode_execute_message_from_ground);

    esp_now_peer_info_t connection_with_ground_esp_peer_info = {};
    memcpy(connection_with_ground_esp_peer_info.peer_addr, ground_esp32_mac_address, 6);
    connection_with_ground_esp_peer_info.channel = 0;
    connection_with_ground_esp_peer_info.encrypt = false;
    while (esp_now_add_peer(&connection_with_ground_esp_peer_info) != ESP_OK) {
        delay(500);
    }
}

// This function runs after te funtion 'setup'.
void loop() {
    esp_task_wdt_reset();
    
    if (millis() - previous_time_received_packet_in_ms > max_safe_timeout_in_ms) {
        aileron_servo.write(90);
        elevator_servo.write(90);
        rudder_servo.write(90);
        motor_front_left_servo.write(90);
        motor_front_right_servo.write(90);
        motor_front_left_throttle.writeMicroseconds(1000);
        motor_front_right_throttle.writeMicroseconds(1000);
        motor_back_centre_throttle.writeMicroseconds(1000);
        Serial.println("throttle_servo.write: 0, at connection lost");
        delay(200);
    } else {
        if ((is_vtol_hover == true || is_vtol_up == true || is_vtol_down == true) && micros() - previous_time_updated_imu_in_us >= time_delay_between_imu_update_in_us) {
            previous_time_updated_imu_in_us = micros();

            if (is_vtol_hover == true) {
                vtol(0);
            } else if (is_vtol_up == true) {
                vtol(1);
            } else if (is_vtol_down == true) {
                vtol(2);
            }
        } else if (is_vtol_hover == false && is_vtol_up == false && is_vtol_down == false && micros() - previous_time_updated_autopilot_in_us >= time_delay_between_autopilot_update_in_us) {
            previous_time_updated_autopilot_in_us = micros();

            autopilot();
        }
        if (is_vtol_hover == false && is_vtol_up == false && is_vtol_down == false && millis() - previous_time_making_motor_front_servo_horizontal_in_ms >= time_delay_between_making_motor_front_servo_horizontal_in_ms) {
            previous_time_making_motor_front_servo_horizontal_in_ms = millis();
            if (new_motor_front_left_servo_angle != 0) {//change 'new_motor_front_left_servo_angle != 0' to appropriate value
                new_motor_front_left_servo_angle = new_motor_front_left_servo_angle - 1;//change 'new_motor_front_left_servo_angle +/- 1' to appropriate value
                motor_front_left_servo.write(constrain(new_motor_front_left_servo_angle, 0, 135));
            }
            if (new_motor_front_right_servo_angle != 0) {//change 'new_motor_front_right_servo_angle != 0' to appropriate value
                new_motor_front_right_servo_angle = new_motor_front_right_servo_angle - 1;//change 'new_motor_front_right_servo_angle +/- 1' to appropriate value
                motor_front_right_servo.write(constrain(new_motor_front_right_servo_angle, 0, 135));
            }
        }
    }
}