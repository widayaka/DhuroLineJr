#include "DhuroLineJr.h"
#include "EEPROM.h"
#include "Servo.h"
#include "Arduino.h"

//PID Controller Parameter Declaration
float kp;
float ki;
float kd;
float PID;
float error;
float d_error;
float i_error;
float last_error;
float T_sampling = 10;
float time_sampling;

// Timer parameter
unsigned long time;
unsigned long current_time;
unsigned long prev_time;

int out_led       = 13;
int sel_led[3]    = {4, 2, 3};
int in_sensor     = A0;
int sel_sensor[3] = {A1, A2, A3};

//int pin_motor_left_a  = 10, 
//    pin_motor_left_b  = 9;
//int pin_motor_right_a = 6,  
//    pin_motor_right_b = 5;

int pin_motor_left_a  = 9;
int pin_motor_left_b  = 10;
int pin_motor_right_a = 5;  
int pin_motor_right_b = 6;

int motor_type;
    
int bar_led[8] = {0,0,0,0,0,0,0,0};

int adc_putih[8]  = {255,255,255,255,255,255,255,255};
int adc_hitam[8]  = {1,1,1,1,1,1,1,1};
int adc_tengah[8] = {1,1,1,1,1,1,1,1};
int adc_sensor[8];
int hasil_sensor[8];
int color = black;
int sensorbin;
int menu = 0; 
int pilih = 0;

int line_color = black;
int flag_tracemode = cc;

void linecolor(int linecolor){
    if(linecolor == black)  line_color = black;
    if(linecolor == white)  line_color = white;
  }

void tracemode(int dirtracemode){
  flag_tracemode = dirtracemode;
}

void robot_init(){
    pinMode(out_led, OUTPUT);  for(int i = 0; i < 4; i++){pinMode(sel_led[i], OUTPUT);}
    pinMode(in_sensor, INPUT); for(int i = 0; i < 4; i++){pinMode(sel_sensor[i], OUTPUT);}
  
    pinMode(pin_button_ok,    INPUT_PULLUP);
    pinMode(pin_button_plus,  INPUT_PULLUP);
    pinMode(pin_button_minus, INPUT_PULLUP);
    
    pinMode(pin_motor_left_a, OUTPUT);  
    pinMode(pin_motor_left_b, OUTPUT);
    pinMode(pin_motor_right_a, OUTPUT); 
    pinMode(pin_motor_right_b, OUTPUT);
    
    time_sampling = (float)T_sampling/1000;
}

void MotorType(int type){
    motor_type = type;
    if (motor_type == N20_100RPM)        {setPIDGain(30,0,0);}
    if (motor_type == N20_300RPM)        {setPIDGain(40,0,1.75);}
    if (motor_type == FLYINGDC_600RPM)   {setPIDGain(20,0,0.5);}
    if (motor_type == FLYINGDC_1000RPM)  {setPIDGain(20,0,0.5);}
}

void running_led(int delayled){
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led0
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1], HIGH);  digitalWrite(sel_led[2],  LOW);    delay(delayled); //led1
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1], HIGH);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led2
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0], HIGH);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2],  LOW);    delay(delayled); //led3
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0], HIGH);   digitalWrite(sel_led[1], HIGH);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led4
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2],  LOW);    delay(delayled); //led5
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0], HIGH);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led6
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0], HIGH);   digitalWrite(sel_led[1], HIGH);  digitalWrite(sel_led[2],  LOW);    delay(delayled); //led7
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0], HIGH);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led6
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2],  LOW);    delay(delayled); //led5
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0], HIGH);   digitalWrite(sel_led[1], HIGH);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led4
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0], HIGH);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2],  LOW);    delay(delayled); //led3
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1], HIGH);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led2
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1], HIGH);  digitalWrite(sel_led[2],  LOW);    delay(delayled); //led1
    digitalWrite(out_led, HIGH);  digitalWrite(sel_led[0],  LOW);   digitalWrite(sel_led[1],  LOW);  digitalWrite(sel_led[2], HIGH);    delay(delayled); //led0
}

void ledbar0(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0],  LOW); digitalWrite(sel_led[1],  LOW); digitalWrite(sel_led[2], HIGH); delay(1);} //led0
void ledbar1(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0],  LOW); digitalWrite(sel_led[1], HIGH); digitalWrite(sel_led[2],  LOW); delay(1);} //led1
void ledbar2(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0],  LOW); digitalWrite(sel_led[1], HIGH); digitalWrite(sel_led[2], HIGH); delay(1);} //led2
void ledbar3(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0], HIGH); digitalWrite(sel_led[1],  LOW); digitalWrite(sel_led[2],  LOW); delay(1);} //led3
void ledbar4(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0], HIGH); digitalWrite(sel_led[1], HIGH); digitalWrite(sel_led[2], HIGH); delay(1);} //led4
void ledbar5(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0],  LOW); digitalWrite(sel_led[1],  LOW); digitalWrite(sel_led[2],  LOW); delay(1);} //led5
void ledbar6(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0], HIGH); digitalWrite(sel_led[1],  LOW); digitalWrite(sel_led[2], HIGH); delay(1);} //led6
void ledbar7(bool on){digitalWrite(out_led, on);  digitalWrite(sel_led[0], HIGH); digitalWrite(sel_led[1], HIGH); digitalWrite(sel_led[2],  LOW); delay(1);} //led7

void ledbarSet(int led0, int led1, int led2, int led3, int led4, int led5, int led6, int led7){
    ledbar0(led0); ledbar1(led1); ledbar2(led2); ledbar3(led3); ledbar4(led4); ledbar5(led5); ledbar6(led6); ledbar7(led7);
}

void readAnalogSensor(){
    digitalWrite(sel_sensor[0], HIGH);   digitalWrite(sel_sensor[1], HIGH);  digitalWrite(sel_sensor[2], HIGH);   adc_sensor[0] = analogRead(in_sensor);
    digitalWrite(sel_sensor[0],  LOW);   digitalWrite(sel_sensor[1], HIGH);  digitalWrite(sel_sensor[2], HIGH);   adc_sensor[1] = analogRead(in_sensor);
    digitalWrite(sel_sensor[0],  LOW);   digitalWrite(sel_sensor[1],  LOW);  digitalWrite(sel_sensor[2], HIGH);   adc_sensor[2] = analogRead(in_sensor);
    digitalWrite(sel_sensor[0], HIGH);   digitalWrite(sel_sensor[1],  LOW);  digitalWrite(sel_sensor[2], HIGH);   adc_sensor[3] = analogRead(in_sensor);
    digitalWrite(sel_sensor[0],  LOW);   digitalWrite(sel_sensor[1], HIGH);  digitalWrite(sel_sensor[2],  LOW);   adc_sensor[4] = analogRead(in_sensor);
    digitalWrite(sel_sensor[0], HIGH);   digitalWrite(sel_sensor[1], HIGH);  digitalWrite(sel_sensor[2],  LOW);   adc_sensor[5] = analogRead(in_sensor);
    digitalWrite(sel_sensor[0],  LOW);   digitalWrite(sel_sensor[1],  LOW);  digitalWrite(sel_sensor[2],  LOW);   adc_sensor[6] = analogRead(in_sensor);
    digitalWrite(sel_sensor[0], HIGH);   digitalWrite(sel_sensor[1],  LOW);  digitalWrite(sel_sensor[2],  LOW);   adc_sensor[7] = analogRead(in_sensor);
    for(int i = 0; i < 8; i++){adc_sensor[i] = map(adc_sensor[i],0,1023,0,255);}
}

void sensorCalibration(){
    readAnalogSensor();
    for(int i = 0; i < 8; i++){
      if(adc_sensor[i] > adc_hitam[i]) adc_hitam[i] = adc_sensor[i];
      if(adc_sensor[i] < adc_putih[i]) adc_putih[i] = adc_sensor[i];
      adc_tengah[i] = adc_putih[i] + (adc_hitam[i] - adc_putih[i]) / 2;
      if(adc_sensor[i] > adc_tengah[i]) hasil_sensor[i] = 1;
      if(adc_sensor[i] < adc_tengah[i]) hasil_sensor[i] = 0;
    }
    
    if(hasil_sensor[0] == 1){ledbar0(0);} else{ledbar0(1);} 
    if(hasil_sensor[1] == 1){ledbar1(0);} else{ledbar1(1);}
    if(hasil_sensor[2] == 1){ledbar2(0);} else{ledbar2(1);} 
    if(hasil_sensor[3] == 1){ledbar3(0);} else{ledbar3(1);}
    if(hasil_sensor[4] == 1){ledbar4(0);} else{ledbar4(1);} 
    if(hasil_sensor[5] == 1){ledbar5(0);} else{ledbar5(1);}
    if(hasil_sensor[6] == 1){ledbar6(0);} else{ledbar6(1);} 
    if(hasil_sensor[7] == 1){ledbar7(0);} else{ledbar7(1);}
    
    while(PUSH_BUTTON_OK_IS_PRESSED){for(int i = 0; i < 8; i++){EEPROM.update(i, adc_tengah[i]); delay(5); menu = 0;}}
}

void displayBinarySensor(){
    readAnalogSensor();
    for (int i = 0; i < 8; i++){
      if (adc_sensor[i] > EEPROM.read(i))  hasil_sensor[i] = 1;
      if (adc_sensor[i] < EEPROM.read(i))  hasil_sensor[i] = 0;
    }
    
    if(hasil_sensor[0] == 1){ledbar0(0);} else{ledbar0(1);} 
    if(hasil_sensor[1] == 1){ledbar1(0);} else{ledbar1(1);}
    if(hasil_sensor[2] == 1){ledbar2(0);} else{ledbar2(1);} 
    if(hasil_sensor[3] == 1){ledbar3(0);} else{ledbar3(1);}
    if(hasil_sensor[4] == 1){ledbar4(0);} else{ledbar4(1);} 
    if(hasil_sensor[5] == 1){ledbar5(0);} else{ledbar5(1);}
    if(hasil_sensor[6] == 1){ledbar6(0);} else{ledbar6(1);} 
    if(hasil_sensor[7] == 1){ledbar7(0);} else{ledbar7(1);}
    
    while(PUSH_BUTTON_OK_IS_PRESSED)  {delay(5); menu = 0;}
}

void displayBinarySensorStby(){
    readAnalogSensor();
    for (int i = 0; i < 8; i++){
      if (adc_sensor[i] > EEPROM.read(i))  hasil_sensor[i] = 1;
      if (adc_sensor[i] < EEPROM.read(i))  hasil_sensor[i] = 0;
    }
    
    if(hasil_sensor[0] == 1){ledbar0(0);} else{ledbar0(1);} 
    if(hasil_sensor[1] == 1){ledbar1(0);} else{ledbar1(1);}
    if(hasil_sensor[2] == 1){ledbar2(0);} else{ledbar2(1);} 
    if(hasil_sensor[3] == 1){ledbar3(0);} else{ledbar3(1);}
    if(hasil_sensor[4] == 1){ledbar4(0);} else{ledbar4(1);} 
    if(hasil_sensor[5] == 1){ledbar5(0);} else{ledbar5(1);}
    if(hasil_sensor[6] == 1){ledbar6(0);} else{ledbar6(1);} 
    if(hasil_sensor[7] == 1){ledbar7(0);} else{ledbar7(1);}
}

void readBinarySensor(){
    if(color == black){
      readAnalogSensor();
      for (int i = 0; i < 8; i++){
        readAnalogSensor();
        if (adc_sensor[i] > EEPROM.read(i))  hasil_sensor[i] = 1;
        if (adc_sensor[i] < EEPROM.read(i))  hasil_sensor[i] = 0;
      }
    }
    
    if(color == white){
      readAnalogSensor();
      for (int i = 0; i < 8; i++){
        readAnalogSensor();
        if (adc_sensor[i] > EEPROM.read(i))  hasil_sensor[i] = 0;
        if (adc_sensor[i] < EEPROM.read(i))  hasil_sensor[i] = 1;
      }
    }
    
    sensorbin = (hasil_sensor[0] * 1) + 
                (hasil_sensor[1] * 2) + 
                (hasil_sensor[2] * 4) + 
                (hasil_sensor[3] * 8) + 
                (hasil_sensor[4] * 16) + 
                (hasil_sensor[5] * 32) + 
                (hasil_sensor[6] * 64) + 
                (hasil_sensor[7] * 128);
                
    if(hasil_sensor[0] == 1){ledbar0(0);} else{ledbar0(1);} 
    if(hasil_sensor[1] == 1){ledbar1(0);} else{ledbar1(1);}
    if(hasil_sensor[2] == 1){ledbar2(0);} else{ledbar2(1);} 
    if(hasil_sensor[3] == 1){ledbar3(0);} else{ledbar3(1);}
    if(hasil_sensor[4] == 1){ledbar4(0);} else{ledbar4(1);} 
    if(hasil_sensor[5] == 1){ledbar5(0);} else{ledbar5(1);}
    if(hasil_sensor[6] == 1){ledbar6(0);} else{ledbar6(1);} 
    if(hasil_sensor[7] == 1){ledbar7(0);} else{ledbar7(1);}
}

void setPIDGain(float vkp, float vki, float vkd){
    kp = vkp;
    ki = vki;
    kd = vkd;
}

void lineTrace(int speed){
    int spr, spl;
    readBinarySensor();
    
    switch(sensorbin){
      case 0b00000001: error = 7;   break;
      case 0b00000011: error = 6;   break;
      case 0b00000010: error = 5;   break;
      case 0b00000110: error = 4;   break;
      case 0b00000100: error = 3;   break;
      case 0b00001100: error = 2;   break;
      case 0b00001000: error = 1;   break;
      case 0b00011000: error = 0;   break;
      case 0b00010000: error = -1;  break;
      case 0b00110000: error = -2;  break;
      case 0b00100000: error = -3;  break;
      case 0b01100000: error = -4;  break;
      case 0b01000000: error = -5;  break;
      case 0b11000000: error = -6;  break;
      case 0b10000000: error = -7;  break;
    }

    if (flag_tracemode == ll){
      if(line_color == black){
        if(hasil_sensor[5] == 1 || hasil_sensor[6] == 1) {error = -7;}
      }
    
      if(line_color == white){
        if(hasil_sensor[5] == 0 || hasil_sensor[6] == 0) {error = -7;}
      }
    }

    if (flag_tracemode == rr){
      if(line_color == black){
        if(hasil_sensor[1] == 1 || hasil_sensor[2] == 1) {error = 7;}
      }
    
      if(line_color == white){
        if(hasil_sensor[1] == 0 || hasil_sensor[2] == 0) {error = 7;}
      }
    }
    
    time = millis();
    i_error = i_error + ((float)error * time_sampling);
    d_error = ((float)(error - last_error)) / time_sampling;
    PID = (float)(error * kp) + (d_error * kd) + (i_error * ki);
    spr = speed - PID;
    spl = speed + PID;
    if(spl > 255)  {spl = 255;} else if(spl < -255)  {spl = -255;}
    if(spr > 255)  {spr = 255;} else if(spr < -255)  {spr = -255;}
    call_motor(spl,spr);
    last_error = error;
}

void execute(int v_speed){
    current_time = millis();
    v_speed = pwm_conv(v_speed);
    Serial.println(v_speed);
    if(current_time - prev_time >= T_sampling)  {lineTrace(v_speed);  prev_time = current_time;}
}

void call_motor(int vl, int vr){
    if(vl < 0)      {analogWrite(pin_motor_left_a, 0);    analogWrite(pin_motor_left_b,vl * -1);}
    else if(vl > 0) {analogWrite(pin_motor_left_a,vl);    analogWrite(pin_motor_left_b,  0);}
    else            {analogWrite(pin_motor_left_a, 0);    analogWrite(pin_motor_left_b,  0);}

    if(vr < 0)      {analogWrite(pin_motor_right_a, 0);   analogWrite(pin_motor_right_b,vr * -1);}
    else if(vr > 0) {analogWrite(pin_motor_right_a,vr);   analogWrite(pin_motor_right_b,  0);}
    else            {analogWrite(pin_motor_right_a, 0);   analogWrite(pin_motor_right_b,  0);}
}

void drive_motor(int vl, int vr){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
}

void stop_end(){
    call_motor(0,0);
    while(1);
}

void homescreen(){
    switch(pilih){
      case 0: 
        pilih = 1; 
      break;
  
      // run path planning
      case 1:
        displayBinarySensorStby();
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 1; 
        break;
  
      // run calibration
      case 2: 
        ledbar0(0); ledbar1(1); ledbar2(0); ledbar3(1); ledbar4(0); ledbar5(1); ledbar6(0); ledbar7(1); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 2; 
        break;
  
      // Start from CP1
      case 3: 
        ledbar0(1); ledbar1(0); ledbar2(0); ledbar3(0); ledbar4(0); ledbar5(0); ledbar6(0); ledbar7(0); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 3; 
        break;
  
      // Start from CP2
      case 4: 
        ledbar0(1); ledbar1(1); ledbar2(0); ledbar3(0); ledbar4(0); ledbar5(0); ledbar6(0); ledbar7(0); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 4; 
        break;
  
      // Start from CP3
      case 5: 
        ledbar0(1); ledbar1(1); ledbar2(1); ledbar3(0); ledbar4(0); ledbar5(0); ledbar6(0); ledbar7(0); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 5; 
        break;
  
      // Start from CP4
      case 6: 
        ledbar0(1); ledbar1(1); ledbar2(1); ledbar3(1); ledbar4(0); ledbar5(0); ledbar6(0); ledbar7(0); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 6; 
        break;
  
      // Start from CP5
      case 7: 
        ledbar0(1); ledbar1(1); ledbar2(1); ledbar3(1); ledbar4(1); ledbar5(0); ledbar6(0); ledbar7(0); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 7; 
        break;
  
      // Start from CP6
      case 8: 
        ledbar0(1); ledbar1(1); ledbar2(1); ledbar3(1); ledbar4(1); ledbar5(1); ledbar6(0); ledbar7(0); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 8; 
        break;
  
      // Start from CP7
      case 9: 
        ledbar0(1); ledbar1(1); ledbar2(1); ledbar3(1); ledbar4(1); ledbar5(1); ledbar6(1); ledbar7(0); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 9; 
        break;
  
      // Start from CP8
      case 10: 
        ledbar0(1); ledbar1(1); ledbar2(1); ledbar3(1); ledbar4(1); ledbar5(1); ledbar6(1); ledbar7(1); 
        while(PUSH_BUTTON_OK_IS_PRESSED)  menu = 10; 
        break;
        
      case 11: 
        pilih = 10; 
      break;
    }
    if(PUSH_BUTTON_MINUS_IS_PRESSED) {delay(200); pilih++;}
    if(PUSH_BUTTON_PLUS_IS_PRESSED)  {delay(200); pilih--;}
}

int pwm_conv(int val){
    if (val > 20) val = 20;
    else if (val < -20) val = -20;
    val = map(val, -20, 20, -255, 255);
    return val;
}

int map_brake_value(int vbreaktime){
    if (vbreaktime > 20)vbreaktime = 20;
    else if (vbreaktime < -20)vbreaktime = -20;
    vbreaktime = map(vbreaktime,-20,20,-500,500);
    return vbreaktime;
}

void line(int mode, int count, int v_speed, int breaktime){
    v_speed = pwm_conv(v_speed);
    readBinarySensor();
  
    switch(mode){
      case ff: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[1] != 1 || hasil_sensor[6] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[1] == 1 || hasil_sensor[6] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[1] != 0 || hasil_sensor[6] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[1] == 0 || hasil_sensor[6] == 0) {lineTrace(v_speed);}
        }
      }
      break;
  
      case fr: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[0] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[0] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case fr2: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[0] != 1 || hasil_sensor[1] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 1 || hasil_sensor[1] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[0] != 0 || hasil_sensor[1] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 0 || hasil_sensor[0] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case fr3: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[0] != 1 || hasil_sensor[1] != 1 || hasil_sensor[2] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 1 || hasil_sensor[1] == 1 || hasil_sensor[2] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[0] != 0 || hasil_sensor[1] != 0 || hasil_sensor[2] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 0 || hasil_sensor[1] == 0 || hasil_sensor[2] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case fl: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[7] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[7] == 1) {lineTrace(v_speed);}
      }
        
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[7] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[7] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case fl2: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[7] != 1 || hasil_sensor[6] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[7] == 1 || hasil_sensor[6] == 1) {lineTrace(v_speed);}
      }
        
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[7] != 0 || hasil_sensor[6] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[7] == 0 || hasil_sensor[6] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
    case fl3: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[7] != 1 || hasil_sensor[6] != 1 || hasil_sensor[5] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[7] == 1 || hasil_sensor[6] == 1 || hasil_sensor[5] == 1) {lineTrace(v_speed);}
      }
        
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[7] != 0 || hasil_sensor[6] != 0 || hasil_sensor[5] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[7] == 0 || hasil_sensor[6] == 0 || hasil_sensor[5] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
    
    breaktime = map_brake_value(breaktime);
    if(breaktime < 0)       {drive_motor(v_speed, v_speed);    delay(-breaktime); drive_motor(0,0);}
    else if(breaktime > 0)  {drive_motor(-v_speed, -v_speed);  delay(breaktime);  drive_motor(0,0);}
  }
}

void sline(int mode, int count, int v_speed, int breaktime){
    v_speed = pwm_conv(v_speed);
    readBinarySensor();
  
    switch(mode){
      case s0: 
      for(int i = 0; i < count; i++){
        if(line_color == black){readBinarySensor(); while(hasil_sensor[0] != 1) {lineTrace(v_speed);}}
        if(line_color == white){readBinarySensor(); while(hasil_sensor[0] != 0) {lineTrace(v_speed);}}
      }
      break;
  
      case s1: 
      for(int i = 0; i < count; i++){
        if(line_color == black){readBinarySensor(); while(hasil_sensor[1] != 1) {lineTrace(v_speed);}}
        if(line_color == white){readBinarySensor(); while(hasil_sensor[1] != 0) {lineTrace(v_speed);}}
      }
      break;
  
      case s2: 
      for(int i = 0; i < count; i++){
        if(line_color == black){readBinarySensor(); while(hasil_sensor[2] != 1) {lineTrace(v_speed);}}
        if(line_color == white){readBinarySensor(); while(hasil_sensor[2] != 0) {lineTrace(v_speed);}}
      }
      break;
  
      case s3: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[3] != 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[3] != 0) {lineTrace(v_speed);}
        }
      }
      break;
  
      case s4: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[4] != 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[4] != 0) {lineTrace(v_speed);}
        }
      }
      break;
  
      case s5: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[5] != 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[5] != 0) {lineTrace(v_speed);}
        }
      }
      break;
  
      case s6: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[6] != 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[6] != 0) {lineTrace(v_speed);}
        }
      }
      break;
  
      case s7: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[7] != 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[7] != 0) {lineTrace(v_speed);}
        }
      }
      break;
  
      case s0+s1: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[0] != 1 && hasil_sensor[1] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 1 && hasil_sensor[1] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[0] != 0 && hasil_sensor[1] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 0 && hasil_sensor[1] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case s1+s2: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[1] != 1 && hasil_sensor[2] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[1] == 1 && hasil_sensor[2] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[1] != 0 && hasil_sensor[2] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[1] == 0 && hasil_sensor[2] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case s0+s1+s2: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[0] != 1 && hasil_sensor[1] != 1 && hasil_sensor[2] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 1 && hasil_sensor[1] == 1 && hasil_sensor[2] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[0] != 0 && hasil_sensor[1] != 0 && hasil_sensor[2] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[0] == 0 && hasil_sensor[1] == 0 && hasil_sensor[2] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case s5+s6+s7: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[5] != 1 && hasil_sensor[6] != 1 && hasil_sensor[7] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[5] == 1 && hasil_sensor[6] == 1 && hasil_sensor[7] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[5] != 0 && hasil_sensor[6] != 0 && hasil_sensor[7] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[5] == 0 && hasil_sensor[6] == 0 && hasil_sensor[7] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case s5+s6: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[5] != 1 && hasil_sensor[6] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[5] == 1 && hasil_sensor[6] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[5] != 0 && hasil_sensor[6]) {lineTrace(v_speed);}
          while(hasil_sensor[5] == 0 && hasil_sensor[6]) {lineTrace(v_speed);}
        } 
      }
      break;
  
      case s6+s7: 
      for(int i = 0; i < count; i++){
      if(line_color == black){
          readBinarySensor();
          while(hasil_sensor[6] != 1 && hasil_sensor[7] != 1) {lineTrace(v_speed);}
          while(hasil_sensor[6] == 1 && hasil_sensor[7] == 1) {lineTrace(v_speed);}
      }
      
      if(line_color == white){
          readBinarySensor();
          while(hasil_sensor[6] != 0 && hasil_sensor[7] != 0) {lineTrace(v_speed);}
          while(hasil_sensor[6] == 0 && hasil_sensor[7] == 0) {lineTrace(v_speed);}
        } 
      }
      break;
    
    breaktime = map_brake_value(breaktime);
    if(breaktime < 0)       {drive_motor(v_speed, v_speed);    delay(-breaktime); drive_motor(0,0);}
    else if(breaktime > 0)  {drive_motor(-v_speed, -v_speed);  delay(breaktime);  drive_motor(0,0);}
  }
}

void lineleft(int v_speed, int delayValue, int breaktime){
  
}

void lineright(int v_speed, int delayValue, int breaktime){
  
}

void lostline(int v_speed, int delayValue, int breaktime){
  
}

void findline(int v_speed, int delayValue, int breaktime){
  
}

void linedelay(int v_speed, int delayValue, int breaktime){
    v_speed = pwm_conv(v_speed);
    readBinarySensor();
    
    do{
        lineTrace(v_speed); 
      } while(delayValue--);
      
    breaktime = map_brake_value(breaktime);
    if(breaktime < 0)       {drive_motor(v_speed, v_speed);    delay(-breaktime); drive_motor(0,0);}
    else if(breaktime > 0)  {drive_motor(-v_speed, -v_speed);  delay(breaktime);  drive_motor(0,0);}
}

void left(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[5] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[5] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[5] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[5] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left7(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[0] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[0] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[0] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[0] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left6(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[1] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[1] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[1] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[1] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left5(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[2] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[2] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[2] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[2] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left4(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[3] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[3] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[3] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[3] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left3(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[4] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[4] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[4] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[4] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left2(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[5] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[5] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[5] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[5] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left1(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[6] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[6] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[6] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[6] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void left0(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
    if(line_color == black){
      readBinarySensor();
      call_motor(vl, vr);
      while(hasil_sensor[7] != 1)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[7] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
      
    if(line_color == white){
      readBinarySensor();
      call_motor(vl,vr);
      while(hasil_sensor[7] != 0)  {readBinarySensor(); call_motor(vl,vr);}
      while(hasil_sensor[7] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                    delay(dtime); drive_motor(0,0);}
    }
}

void right(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[2] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[2] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[2] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[2] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
}
  
void right0(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[0] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[0] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[0] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[0] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
}

void right1(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[1] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[1] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[1] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[1] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
  }
  
void right2(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[2] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[2] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[2] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[2] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
}

void right3(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[3] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[3] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[3] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[3] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
  }
  
void right4(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[4] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[4] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[4] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[4] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
}

void right5(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[5] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[5] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[5] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[5] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
  }
  
void right6(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[6] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[6] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[6] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[6] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
}

void right7(int vl, int vr, int dtime){
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr);
    
      if(line_color == black){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[7] != 1)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[7] == 1)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
      
      if(line_color == white){
        readBinarySensor();
        call_motor(vl,vr);
        while(hasil_sensor[7] != 0)  {readBinarySensor(); call_motor(vl,vr);}
        while(hasil_sensor[7] == 0)  {readBinarySensor(); call_motor(vl,vr); 
                                      delay(dtime); drive_motor(0,0);}
      }
}

void motor(int vl, int vr, int timer, int vbreaktime){
    vbreaktime = map_brake_value(vbreaktime);
    vl = pwm_conv(vl);  vr = pwm_conv(vr);
    call_motor(vl,vr); delay(timer);
    call_motor(-vl,-vr); delay(vbreaktime);
    call_motor(0,0);
  }
  
void manualdrive(int vl, int vr, int dtime, int breaktime){
    do {
      drive_motor(vl,vr);
    } while (dtime--);
  
    breaktime = map_brake_value(breaktime);
    if(breaktime < 0)       {drive_motor(vl, vr);    delay(-breaktime); drive_motor(0,0);}
    else if(breaktime > 0)  {drive_motor(vl*-1, vr*-1);  delay(breaktime);  drive_motor(0,0);}  
}