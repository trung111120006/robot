#ifndef PINS_H
#define PINS_H

// ======================================================
// L298N MOTOR DRIVER
// ENA/ENB dung PWM de dieu khien toc do.
// Neu muon PWM, hay thao jumper ENA/ENB tren module L298N.
// ======================================================

// Motor trai
#define ENA 25
#define IN1 26
#define IN2 27

// Motor phai
#define ENB 13
#define IN3 14
#define IN4 12

// ======================================================
// ENCODER FC-03
// GPIO 34/35 chi input, can dien tro keo ngoai neu cam bien
// cua ban khong co san mach keo len/keo xuong.
// ======================================================

#define LEFT_ENCODER_PIN 34
#define RIGHT_ENCODER_PIN 35

// ======================================================
// ULTRASONIC SRF-05
// Echo SRF-05 thuong la 5V, can chia ap/level shifter ve 3.3V
// truoc khi dua vao ESP32.
// ======================================================

// Cam bien truoc
#define FRONT_TRIG_PIN 32
#define FRONT_ECHO_PIN 33

// Cam bien trai
#define LEFT_TRIG_PIN 18
#define LEFT_ECHO_PIN 19

// Cam bien phai
#define RIGHT_TRIG_PIN 21
#define RIGHT_ECHO_PIN 22

#endif
