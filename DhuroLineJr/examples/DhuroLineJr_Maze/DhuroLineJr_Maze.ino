/*
  Project       : Dhuro Line Jr
  Affiliation   : Dhurobotic
  Year          : 2026

  Dhuro Line Jr Sensor[number] and Position
  =============================
                                     ^^^
                                     |||
                                    front
                                sensor number
  [7]       [6]       [5]       [4]       [3]       [2]       [1]       [0]

  X = dont' care
  1 = line detected
  0 = line undetected

  Dhuro Line Jr Programming Manual
  ================================
  Program Function:
  1. line(mode, counter, speed, brake)              ----> robot stop after sensor crossed the line                        || example : line(fl, 1, 20, 1);
  2. sline(sensor, speed, brake)                    ----> robot stop when sensor detect the line                          || example : sline(s0, 20, 1);
  3. linedelay(speed, timer, brake)                 ----> robot follow the line by given timer value                      || example : linedelay(20, 100, 1);
  4. turn left function                             ----> robot turn left and stop after sensor[number] detect the line   || example : left(-20, 20, 1);
      left(speed left, speed right, brake)          . . . sensor[5] detect the line                                       
      left0(speed left, speed right, brake)         . . . sensor[7] detect the line
      left1(speed left, speed right, brake)         . . . sensor[6] detect the line
      left2(speed left, speed right, brake)         . . . sensor[5] detect the line
      left3(speed left, speed right, brake)         . . . sensor[4] detect the line
      left4(speed left, speed right, brake)         . . . sensor[3] detect the line
      left5(speed left, speed right, brake)         . . . sensor[2] detect the line
      left6(speed left, speed right, brake)         . . . sensor[1] detect the line
      left7(speed left, speed right, brake)         . . . sensor[0] detect the line
  5. turn right function                            ----> robot turn right and stop after sensor[number] detect the line  || example : right(-20, 20, 1);
      right(speed left, speed right, brake)         . . . sensor[2] detect the line
      right0(speed left, speed right, brake)        . . . sensor[0] detect the line
      right1(speed left, speed right, brake)        . . . sensor[1] detect the line
      right2(speed left, speed right, brake)        . . . sensor[2] detect the line
      right3(speed left, speed right, brake)        . . . sensor[3] detect the line
      right4(speed left, speed right, brake)        . . . sensor[4] detect the line
      right5(speed left, speed right, brake)        . . . sensor[5] detect the line
      right6(speed left, speed right, brake)        . . . sensor[6] detect the line
      right7(speed left, speed right, brake)        . . . sensor[7] detect the line
  6. motor(speed left, speed right, timer, brake)   ----> manually control the motor by giving speed and timer value      || example : motor(20,-20, 100, 1);

  Dhuro Line Jr Input Parameter
  =============================
  1. Speed and Direction Value                         : -20 <-> 20
  2. Brake Value (motor backward drive)                : -20 <-> 20
  3. Sensor Selection (for "sline" function)
      s0 = sensor[0]
      s1 = sensor[1]
      s2 = sensor[2]
      s3 = sensor[3]
      s4 = sensor[4]
      s5 = sensor[5]
      s6 = sensor[6]
      s7 = sensor[7]
      s0 + s1 = sensor[0] and sensor[1]
      s1 + s2 = sensor[1] and sensor[2]
      s0 + s1 + s2 = sensor[0] and sensor[1] and sensor[2]
      s5 + s6 = sensor[5] and sensor[6]
      s6 + s7 = sensor[6] and sensor[7]
      s5 + s6 + s7 = sensor[5] and sensor[6] and sensor[7]
  4. Detection Mode (for "line" function)
      ff = sensor[1] or sensor[6]
      fr = sensor[0]
      fr2 = sensor[0] or sensor[1]
      fr3 = sensor[0] or sensor[1] or sensor[3]
      fl = sensor[7]
      fl2 = sensor[6] or sensor[7]
      fl3 = sensor[5] or sensor[6] or sensor[7]
*/

#include "DhuroLineJr.h"

void start_all(void);
void start_cp1(void);
void start_cp2(void);
void start_cp3(void);
void start_cp4(void);
void start_cp5(void);
void start_cp6(void);
void start_cp7(void);
void start_cp8(void);

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  robot_init();

  MotorType(N20_300RPM);
  linecolor(black);
  tracemode(cc);
}

void loop() {
  // put your main code here, to run repeatedly:
  while(menu == 0)  {homescreen();}
  while(menu == 1)  {start_all(); stop_end();}
  while(menu == 2)  {sensorCalibration();}
  while(menu == 3)  {start_cp1(); stop_end();}
  while(menu == 4)  {start_cp2(); stop_end();}
  while(menu == 5)  {start_cp3(); stop_end();}
  while(menu == 6)  {start_cp4(); stop_end();}
  while(menu == 7)  {start_cp5(); stop_end();}
  while(menu == 8)  {start_cp6(); stop_end();}
  while(menu == 9)  {start_cp7(); stop_end();}
  while(menu == 10) {start_cp8(); stop_end();}
}

void start_all(){
  // isi path plan dari start di sini 
  
}

void start_cp1(){
  // isi path plan dari cp1 di sini
  
}

void start_cp2(){
  // isi path plan dari cp2 di sini 

}

void start_cp3(){
  // isi path plan dari cp3 di sini 

}

void start_cp4(){
  // isi path plan dari cp4 di sini 

}

void start_cp5(){
  // isi path plan dari cp5 di sini 

}

void start_cp6(){
  // isi path plan dari cp6 di sini 

}

void start_cp7(){
  // isi path plan dari cp7 di sini 

}

void start_cp8(){
  // isi path plan dari cp8 di sini 

}