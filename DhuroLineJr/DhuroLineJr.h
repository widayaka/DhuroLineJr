#ifndef __DHURO_LINE_JR_H__
#define __DHURO_LINE_JR_H__

#include <stdio.h>
#include "Arduino.h"
#include "EEPROM.h"
#include "Servo.h"

extern int menu;

#define ff    0
#define FF    0
#define fl    1
#define FL    1
#define fr    2
#define FR    2
#define fl2   3
#define FL2   3
#define fr2   4
#define FR2   4
#define fl3   5
#define FL3   5
#define fr3   6
#define FR3   6

#define s0  1
#define s1  3
#define s2  5
#define s3  11
#define s4  13
#define s5  17
#define s6  19
#define s7  23

#define black 1
#define BLACK 1
#define white 0
#define WHITE 0

#define cc 0
#define ll 1
#define rr 2

#define N20_100RPM 0
#define N20_300RPM 1
#define FLYINGDC_600RPM 2
#define FLYINGDC_1000RPM 3

#define pin_button_ok 12 
#define pin_button_plus 11 
#define pin_button_minus 8

#define PUSH_BUTTON_OK_IS_PRESSED    digitalRead(pin_button_ok) == LOW
#define PUSH_BUTTON_PLUS_IS_PRESSED  digitalRead(pin_button_plus) == LOW
#define PUSH_BUTTON_MINUS_IS_PRESSED digitalRead(pin_button_minus) == LOW

void linecolor(int linecolor);
void robot_init(void);
void MotorType(int type);
void running_led(int delayled);
void ledbar0(bool on);
void ledbar1(bool on);
void ledbar2(bool on);
void ledbar3(bool on);
void ledbar4(bool on);
void ledbar5(bool on);
void ledbar6(bool on);
void ledbar7(bool on);
void ledbarSet(int led0, int led1, int led2, int led3, int led4, int led5, int led6, int led7);
void readAnalogSensor(void);
void sensorCalibration(void);
void displayBinarySensor(void);
void displayBinarySensorStby(void);
void readBinarySensor(void);
void setPIDGain(float vkp, float vki, float vkd);
void lineTrace(int speed);
void execute(int v_speed);
void call_motor(int vl, int vr);
void drive_motor(int vl, int vr);
void stop_end(void);
void homescreen(void);

int pwm_conv(int val);
int map_brake_value(int vbreaktime);

void line(int mode, int count, int v_speed, int breaktime);
void sline(int mode, int count, int v_speed, int breaktime);
void lineleft(int v_speed, int delayValue, int breaktime);
void lineright(int v_speed, int delayValue, int breaktime);
void lostline(int v_speed, int delayValue, int breaktime);
void findline(int v_speed, int delayValue, int breaktime);
void linedelay(int v_speed, int delayValue, int breaktime);
void tracemode(int dirtracemode);
void left(int vl, int vr, int dtime);
void left7(int vl, int vr, int dtime);
void left6(int vl, int vr, int dtime);
void left5(int vl, int vr, int dtime);
void left4(int vl, int vr, int dtime);
void left3(int vl, int vr, int dtime);
void left2(int vl, int vr, int dtime);
void left1(int vl, int vr, int dtime);
void left0(int vl, int vr, int dtime);
void right(int vl, int vr, int dtime);
void right0(int vl, int vr, int dtime);
void right1(int vl, int vr, int dtime);
void right2(int vl, int vr, int dtime);
void right3(int vl, int vr, int dtime);
void right4(int vl, int vr, int dtime);
void right5(int vl, int vr, int dtime);
void right6(int vl, int vr, int dtime);
void right7(int vl, int vr, int dtime);
void motor(int vl, int vr, int timer, int vbreaktime);
void manualdrive(int vl, int vr, int dtime, int breaktime);

#endif