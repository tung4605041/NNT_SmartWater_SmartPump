#define BLYNK_TEMPLATE_ID "TMPL6JFsb-MtU"
#define BLYNK_TEMPLATE_NAME "Smart Claifyer"
#define BLYNK_FIRMWARE_VERSION        "0.7.16"
#define BLYNK_PRINT Serial
//#define BLYNK_DEBUG
#define APP_DEBUG
#include "BlynkEdgent.h"

const char sourcePath[] = "C:\\Users\\PC\\OneDrive\\Nviotech\\NVT-PROJECT\\2025\\SmartClarifyer\\01";
const char FWversion[] = BLYNK_FIRMWARE_VERSION;
const char buildTime[] = __DATE__ " " __TIME__;  // เวลา compile

//ModbusDefine
#include <ModbusMaster.h>
ModbusMaster node1,node2,node3,node4,node5,node6;
#define TXpin 4
#define RXpin 16
bool pH1_status,EC1_status,Turbidity1_status;
bool pH2_status,EC2_status,Turbidity2_status;
float Turbidity1ADJ,Turbidity2ADJ;
float pHdata1,pHtemp1;
float pHdata2,pHtemp2;
float ECdata1,TDSdata1;
float ECdata2,TDSdata2;
float Turbidity1,Turbidity1raw,wTemp1;
float Turbidity2,Turbidity2raw,wTemp2;


//interval
unsigned long previousMillis2,currentMillis2;

//OLEDss1036
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#define OLED_RESET     -1 // Reset pin # (or -1 if sharing Arduino reset pin)
#define SCREEN_ADDRESS 0x3C ///< See datasheet for Address; 0x3D for 128x64, 0x3C for 128x32
Adafruit_SSD1306 display(128,64, &Wire, OLED_RESET);
#define OLED_SDA 21
#define OLED_SCL 23
int currentPage = 0;           // เริ่มที่หน้าแรก
const int totalPages = 3;      // จำนวนหน้าทั้งหมด

#define line1 18
#define line2 27
#define line3 36
#define line4 45
#define line5 54

// Pins
const int buttonUpPin = 17;
const int buttonDownPin = 5;
const int confirmPin = 19;
const int altPin = 18;

const int dacOut1Pin = 25;
const int dacOut2Pin = 26;
const int AnalogInPin = 33;
const int ledPin = 15;
bool buttonState,lastButtonState;

// Variables
int outputPercent = 0;
bool confirmPressed = false;
bool screensaved = 0;
int QFl=5,QFe=1;
float Qadj=1.0,MF=1.0;
byte modeEQ;
float CC,dilution,RFR,PFR;
int maxTurbidity=1000,minTurbidity=0;
int minPFR=5;

#include <Preferences.h>
Preferences prefs;

void setup()
{
  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println(F("=== System Boot ==="));
  Serial.print(F("Source Path: ")); Serial.println(sourcePath);
  Serial.print(F("Version    : ")); Serial.println(FWversion);
  Serial.print(F("Build Time : ")); Serial.println(buildTime);
    
  pinMode(buttonUpPin, INPUT_PULLUP);
  pinMode(buttonDownPin, INPUT_PULLUP);
  pinMode(confirmPin, INPUT_PULLUP);
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, HIGH); 
  prefs.begin("config", false);
  outputPercent = prefs.getInt("percent", 0);
  QFl = prefs.getInt("QFl", 0);
  QFe = prefs.getInt("QFe", 0);
  Qadj = prefs.getFloat("Qadj", 0);
  Turbidity1ADJ = prefs.getFloat("Turbidity1ADJ", 0);
  Turbidity2ADJ = prefs.getFloat("Turbidity2ADJ", 0);
  //MF = prefs.getFloat("MF", 0);
  dilution = prefs.getFloat("dilution", 0);
  modeEQ = prefs.getInt("modeEQ", 0);
  
  sendAnalogOutput(outputPercent);  // ให้ DAC ส่งค่าเดิมทันทีหลังเปิดเครื่อง  
  
  Wire.begin(OLED_SDA, OLED_SCL);
  analogSetPinAttenuation(AnalogInPin,ADC_11db);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    while (true);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  updateDisplay();

  xTaskCreatePinnedToCore(
    buttonTask,       // ฟังก์ชัน Task
    "Button Task",    // ชื่อ
    4096,             // Stack size
    NULL,             // พารามิเตอร์
    1,                // Priority
    NULL,             // Handle
    0                 // Core 0
  );

  //Modbus
  Serial1.begin(9600, SERIAL_8N1, RXpin, TXpin); // Rx, Tx
  node1.begin(1, Serial1); 
  node2.begin(2, Serial1); 
  node3.begin(3, Serial1); 
  node4.begin(4, Serial1); 
  node5.begin(5, Serial1); 
  node6.begin(6, Serial1);   
  BlynkEdgent.begin();

  
}

void loop() {
  BlynkEdgent.run();
  TimerRead(5000);
  
  int rssi = WiFi.RSSI(); 
  drawWiFiBars(119, 0, 6, rssi, display);
  TimerPush(60000);

}

unsigned long previousMillis,currentMillis;
void TimerRead(const unsigned long interval)
  { 
    currentMillis = millis();
    if (currentMillis - previousMillis >= interval) {
        previousMillis = currentMillis;
        
  //Modbus485 
    readpHEC485_id1();
    //readEC485_id2();
    readTurbid485_id3();
    readpH485_id4();
    //readEC485_id5();
    //readTurbid485_id6();

    Turbidity1=Turbidity1raw+Turbidity1ADJ;
    Turbidity2=Turbidity2raw+Turbidity2ADJ;
    if (Turbidity1<minTurbidity)Turbidity1=minTurbidity;
    if (Turbidity1>maxTurbidity)Turbidity1=maxTurbidity;
    
    if (Turbidity2<minTurbidity)Turbidity2=minTurbidity;
    if (Turbidity2>maxTurbidity)Turbidity2=maxTurbidity;  
    
    if(Turbidity2<5) MF=0.8; else MF=1.2;

    if(Turbidity1>=30){
      modeEQ=1;
      CC=(0.1921*Turbidity1)+14.543;  // calculate CC(ppm) from T-C Table Eq1
      RFR=(CC/10.0)*(QFe/dilution);   // calculate RFR(L/h)
      RFR=RFR*Qadj;                   // RFR sensitivity manual adjustment
      RFR=RFR*MF;                     // adjust RFR(L/h) with MF from 2nd sensor
      if (RFR>=QFe)RFR=QFe;           // get max bound RFR(L/h)
      PFR=RFR/QFe*100.0;              // convert to PFR(%) use defined pump spec(L/h)
      
      }else{
        modeEQ=0;
        CC=(0.7449*Turbidity1)+0.0373;  // calculate CC(ppm) from T-C Table Eq2
        RFR=(CC/10.0)*(QFe/dilution);   // calculate RFR(L/h)
        RFR=RFR*Qadj;                   // RFR sensitivity manual adjustment
        RFR=RFR*MF;                     // adjust RFR(L/h) with MF from 2nd sensor
        if (RFR>=QFe)RFR=QFe;           // get max bound RFR(L/h)
        PFR=RFR/QFe*100.0;              // convert to PFR(%) use defined pump spec(L/h)
        
        }
    //Low offset
    if (PFR < minPFR) PFR = minPFR; 
    
    updateDisplay(); 
    sendAnalogOutput(PFR);
    }  
    
  }
int ecgX = 0;  // ตำแหน่ง x เริ่มต้นของคลื่น
void drawECGWave(int originX, int originY, int width, int height) {
  static int prevY = originY;
  int amplitude = height / 2;

  // คำนวณตำแหน่ง y ของคลื่นแบบจำลอง (sin wave หรือ step pattern)
  // ตัวอย่างคลื่นแบบ ECG ประมาณคร่าวๆ (มี spike)
  int y;
  int relativeX = ecgX % width;

  if (relativeX == 10) y = originY - amplitude;       // spike up
  else if (relativeX == 11) y = originY + amplitude/2; // down หลัง spike
  else if (relativeX == 12) y = originY;               // back to base
  else y = originY - sin(relativeX * 0.2) * (amplitude / 3);  // waveform smooth

  // ลบเส้นเก่า (optional ถ้าต้องการ clean trace)
  // display.drawFastVLine(originX + relativeX, 0, SCREEN_HEIGHT, BLACK);

  // วาดเส้นจากจุดก่อนหน้าไปจุดใหม่
  display.drawLine(originX + relativeX - 1, prevY, originX + relativeX, y, SSD1306_WHITE);
  prevY = y;

  // แสดงผล
  display.display();

  ecgX++;
  if (ecgX >= width) {
    ecgX = 0;
    display.fillRect(originX, originY - amplitude, width, amplitude * 2, BLACK); // clear area
  }

  delay(30);  // ความเร็วการเลื่อนคลื่น
}
unsigned long previousMillis1,currentMillis1;
void TimerPush(const unsigned long interval)
  { 
    currentMillis1 = millis();
    if (currentMillis1 - previousMillis1 >= interval) {
        previousMillis1 = currentMillis1;

      Blynk.virtualWrite(V1,Turbidity1);
      //Blynk.virtualWrite(V1,0);
      Blynk.virtualWrite(V2,pHdata1);
      Blynk.virtualWrite(V3,ECdata1);
      Blynk.virtualWrite(V4,PFR); 
      //Blynk.virtualWrite(V5,Turbidity2);
      //Blynk.virtualWrite(V6,pHdata2);
      //Blynk.virtualWrite(V7,ECdata2);
      Serial.println("Data is sent to cloud");    

    }   
  }
/*
void readpH485_id1(){
  uint8_t result1;
  float pH1value1,pH1value2;
  result1 = node1.readHoldingRegisters(0, 2); // Adjust the starting address as needed
    if (result1 == node1.ku8MBSuccess) {
    pH1_status=1;
    pH1value1 = node1.getResponseBuffer(0); 
    pH1value2 = node1.getResponseBuffer(1);
    pHdata1=pH1value2/10.0;
    pHdata1=(pHdata1*1.0159)-1.9889;
    pHtemp1=pH1value1/10.0;
    Serial.print("id1 pH1 Received data: ");
    Serial.println(pHdata1);
    //Serial.print("id1 Received data: ");
    //Serial.println(pHtemp1);
  } else {
    pH1_status=0;
    Serial.print("Error id1 Modbus: ");
    Serial.println(result1);
   }

  Serial1.flush();
  delay(50);
 }
 */
 void readpHEC485_id1(){
  uint8_t result1;
  float value1,value2;
  result1 = node1.readHoldingRegisters(0, 2); // Adjust the starting address as needed
    if (result1 == node1.ku8MBSuccess) {
    pH1_status=1;
    value1 = node1.getResponseBuffer(0); 
    value2 = node1.getResponseBuffer(1);
    pHdata1=value1/100.0;
    pHdata1=(pHdata1*0.9757)-0.0065;  //cal Nov2025
    ECdata1=value2/10.0;
    TDSdata1=ECdata1/0.65;

    Serial.print("id1 pH1 Received data: ");
    Serial.println(pHdata1);
    Serial.print(", ");
    Serial.println(ECdata1);
    //Serial.print("id1 Received data: ");
    //Serial.println(pHtemp1);
  } else {
    pH1_status=0;
    Serial.print("Error id1 Modbus: ");
    Serial.println(result1);
   }

  Serial1.flush();
  delay(50);
 }
 void readTurbid485_id3(){
  uint8_t result3;
  result3 = node3.readHoldingRegisters(0, 4); // Adjust the starting address as needed
  if (result3 == node3.ku8MBSuccess) {

    Turbidity1raw = node3.getResponseBuffer(0)/10.0;
    Turbidity1raw = Turbidity1raw*1.35;  
    wTemp1 = node3.getResponseBuffer(1)/10.0;

    Serial.print("id3 Received Float Turbidity: ");
    Serial.print(Turbidity1raw);
    Serial.print(" ,wTemp1: ");
    Serial.println(wTemp1);
    Turbidity1_status=1;
  } else {
    Serial.print("Error id3 Modbus: ");
    Serial.println(result3);
    Turbidity1_status=0;
    Turbidity1raw = 0;
  }
  Serial1.flush();
  delay(50);
} 
 
void readpH485_id4(){
  uint8_t result4;
  float pH2value1,pH2value2;
  result4 = node4.readHoldingRegisters(0, 2); // Adjust the starting address as needed
    if (result4 == node4.ku8MBSuccess) {
    pH2_status=1;
    pH2value1 = node4.getResponseBuffer(0); 
    pH2value2 = node4.getResponseBuffer(1);
    pHdata2=pH2value1/100;
    //pHdata2=(pHdata2*0.9605)-0.3464;
    pHtemp2=pH2value2/10.0;
    Serial.print("id4 pH2 Received data: ");
    Serial.print(pHdata2,2);
    Serial.print(", ");
    Serial.println(pHtemp2,2);
    //Serial.print("id4 Received data: ");
    //Serial.println(pHtemp2);
  } else {
    pH2_status=0;
    Serial.print("Error id4 Modbus: ");
    Serial.println(result4);
   }

  Serial1.flush();
  delay(50);
 }

void readEC485_id5(){
  uint8_t result5;

  result5 = node5.readHoldingRegisters(0, 4); // Adjust the starting address as needed
  if (result5 == node5.ku8MBSuccess) {

    ECdata2 = node5.getResponseBuffer(0); 
    //TDSdata2 = node5.getResponseBuffer(1);

    Serial.print("id5 Received Float EC2: ");
    Serial.println(ECdata2);
    //Serial.println(TDSdata2);
    EC2_status=1;
  } else {
    Serial.print("Error id5 Modbus: ");
    Serial.println(result5);
    EC2_status=0;
  }
  Serial1.flush();
  delay(50);
} 

void readTurbid485_id6(){
  uint8_t result6;
  result6 = node6.readHoldingRegisters(0, 4); // Adjust the starting address as needed
  if (result6 == node6.ku8MBSuccess) {

    Turbidity2raw = node6.getResponseBuffer(0)/10.0;
    Turbidity2raw = Turbidity2raw*1.35;  
    wTemp2 = node6.getResponseBuffer(1)/10.0;

    Serial.print("id6 Received Float Turbidity: ");
    Serial.print(Turbidity2raw);
    Serial.print(" ,wTemp2: ");
    Serial.println(wTemp2);
    Turbidity2_status=1;
  } else {
    Serial.print("Error id6 Modbus: ");
    Serial.println(result6);
    Turbidity2_status=0;
    Turbidity2raw = 0;
  }
  Serial1.flush();
  delay(50);
} 
  
void buttonTask(void *pvParameters) {
  pinMode(buttonUpPin, INPUT_PULLUP);
  pinMode(buttonDownPin, INPUT_PULLUP);
  pinMode(confirmPin, INPUT_PULLUP);
  pinMode(altPin, INPUT_PULLUP);

  while (1) {
  drawECGWave(55,line1+4,20,5);

  if (currentPage == 0) {
    if (digitalRead(buttonUpPin) == LOW) {
      
      Turbidity1ADJ=Turbidity1ADJ+1;
      prefs.putFloat("Turbidity1ADJ", Turbidity1ADJ);
      Serial.print("Adj turbidity1 +1 to");
      Serial.println(Turbidity1ADJ);
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);  // debounce
    }

    if (digitalRead(buttonDownPin) == LOW) {
      
      Turbidity1ADJ=Turbidity1ADJ-1;
      prefs.putFloat("Turbidity1ADJ", Turbidity1ADJ);
      Serial.print("Adj turbidity1 -1 to");
      Serial.println(Turbidity1ADJ);    
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);
     }
    if (digitalRead(confirmPin) == LOW) {
      Qadj += 0.1;
      if (Qadj >2) Qadj=0.1;
      Serial.printf("Set Manual Qadj to %f \n", Qadj);
      prefs.putFloat("Qadj", Qadj);  // save Qadj
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);
     }
   /* if (digitalRead(confirmPin) == LOW) {
      confirmPressed = true;
      Serial.println("confirmPressed");
      sendAnalogOutput(outputPercent);
      prefs.putInt("percent", outputPercent);  // save
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);
     }*/
   }
  if (currentPage == 1) {
  if (digitalRead(buttonUpPin) == LOW) {
      
      Turbidity2ADJ=Turbidity2ADJ+1;
      prefs.putFloat("Turbidity2ADJ", Turbidity2ADJ);
      Serial.print("Adj turbidity2 +1 to");
      Serial.println(Turbidity2ADJ);    
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);  // debounce
    }

    if (digitalRead(buttonDownPin) == LOW) {
            
      Turbidity2ADJ=Turbidity2ADJ-1;
      prefs.putFloat("Turbidity2ADJ", Turbidity2ADJ);
      Serial.print("Adj turbidity2 -1 to");
      Serial.println(Turbidity2ADJ);     
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);
     }
     
    if (digitalRead(confirmPin) == LOW) {
      ESP.restart();
      vTaskDelay(200 / portTICK_PERIOD_MS);  // debounce
     }
   }
  if (currentPage == 2) {
    if (digitalRead(buttonUpPin) == LOW) {
      QFl += 5;
      if ( QFl > 30)  QFl = 5;
      Serial.printf("QFl + 5 to %d m3/h \n", QFl);
      prefs.putInt("QFl", QFl);  // save QFl
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);  // debounce
    }

    if (digitalRead(buttonDownPin) == LOW) {
      QFe += 1;
      if ( QFe > 10)  QFe = 1;
      Serial.printf("QFe + 1 to %d L/h \n", QFe);
      prefs.putInt("QFe", QFe);  // save QFe
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);  // debounce
     }
     
    if (digitalRead(confirmPin) == LOW) {
      dilution += 1;
      if ( dilution > 6)  dilution = 2;
      Serial.printf("dilution + 1 to %d %%\n", dilution);
      prefs.putFloat("dilution", dilution);  // save dilution
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);  // debounce
     }
   }

    if (digitalRead(altPin) == LOW) {
      currentPage = (currentPage + 1) % totalPages;  // วนหน้าไปเรื่อยๆ
      Serial.printf("Switch to Page %d\n", currentPage);
      updateDisplay();
      vTaskDelay(200 / portTICK_PERIOD_MS);  // debounce หน่อย
    }
    
    vTaskDelay(20 / portTICK_PERIOD_MS);  // ป้องกัน busy loop
  }
}

void sendAnalogOutput(int output){
  int dacValue = map(output, 0, 100, 0, 255);
  dacWrite(dacOut1Pin, dacValue);
} 
void updateDisplay() {
  display.clearDisplay();
  OLEDputCenterText("NANOTEC", 0);
  String header1 = "Smart Pump ";
  header1 += BLYNK_FIRMWARE_VERSION;
  OLEDputCenterText(header1, 10);

  if (currentPage == 0) {
    display.setCursor(0, line2);
    display.print("TB:");
    display.print(Turbidity1,1);
    display.print("(");
    display.print(Turbidity1ADJ,0);
    display.print(") NTU (Eq.");
    display.print(modeEQ);
    display.println(")");
    drawBarGraph(0, line3, 95, 8, PFR);
    display.setCursor(98, line3);
    display.print("S");
    display.print(Qadj,1);
    display.setCursor(0, line4);
    display.print("Pump:");
    display.print(PFR,0);
    display.print("%");
    display.print(" Q_f:");
    display.print(RFR,1); 
    display.println(" l/h");
    display.print("CC:");
    display.print(CC,1); 
    display.print(" ppm,");    
    display.print(" MF: ");
    display.print(MF,1);
    
    if (confirmPressed) {
    display.setCursor(100, line2);
    display.println("Set");
    display.display();
    vTaskDelay(1000);
    display.fillRect(92, line2, 70, 8, SSD1306_BLACK);
    confirmPressed = false;     
    }

  } else if (currentPage == 1) {
    OLEDputCenterText("Water Quality", line2);
    display.setCursor(0, line3);
    display.print("TB:");
    display.print(Turbidity1,0);
    display.print("(");
    display.print(Turbidity1ADJ,0);
    display.print(")/");
    display.print(Turbidity2,0);
    display.print("(");
    display.print(Turbidity2ADJ,0);
    display.print(") NTU");
    //OLEDput2data(0,line3,"TB:",Turbidity1,1,"","/",Turbidity2,1," NTU"); 
    OLEDput2data(0,line4,"pH:",pHdata1,2,"","/",pHdata2,2,"");
    OLEDput2data(0,line5,"EC:",ECdata1,1,"","/",ECdata2,1," uS/cm");

  } else if (currentPage == 2) {
    OLEDputCenterText("System Info", line2);
    OLEDput2data(0, line3, "Q_Fl:", QFl, 0, " Q/h", "Dil:", dilution, 0,"%");
    OLEDput1data(0, line4, "Q_Fe:", QFe, 0, " L/h");

  }

  display.display();
}

void drawBarGraph(int x, int y, int width, int height, int percent) {
  // กำหนดขนาดที่วาดตาม % (ไม่เกิน 100)
  int fillWidth = map(percent, 0, 100, 0, width);

  // วาดกรอบสี่เหลี่ยม
  display.drawRect(x, y, width, height, SSD1306_WHITE);

  // วาดส่วนที่เติมภายใน
  display.fillRect(x + 1, y + 1, fillWidth - 2 < 0 ? 0 : fillWidth - 2, height - 2, SSD1306_WHITE);
}

// วาดแท่งสัญญาณ WiFi ตามค่า RSSI
void drawWiFiBars(int x, int y, int height, int rssi, Adafruit_SSD1306 &display) {
  // Normalize RSSI to level 0–4
  int level = 0;
  if (rssi > -55)       level = 4;
  else if (rssi > -65)  level = 3;
  else if (rssi > -75)  level = 2;
  else if (rssi > -85)  level = 1;
  else                  level = 0;

  int barWidth = height / 6;
  int spacing = barWidth + 1;

  for (int i = 0; i < 4; i++) {
    int barHeight = (height * (i + 1)) / 4;
    int bx = x + i * spacing;
    int by = y + height - barHeight;
    if (i < level)
      display.fillRect(bx, by, barWidth, barHeight, SSD1306_WHITE);
    else
      display.drawRect(bx, by, barWidth, barHeight, SSD1306_WHITE);
  }

  // Optional: วาดฐานหรือกรอบ
  //display.drawRect(x - 1, y - 1, spacing * 4, height + 2, SSD1306_WHITE);
}

 void OLEDput1data(int col, int row, String label,float data1,int digit, String post){
  display.setCursor(col, row);
  display.print(label);  
  display.print(data1,digit); 
  display.println(post);    
  display.display();
  }
void OLEDput2data(int col, int row, String label1, float data1,int digit1, String post1,String label2,float data2,int digit2,String post2){
  display.setCursor(col, row);
  display.print(label1); 
  display.print(data1,digit1); 
  display.print(post1);
  display.print(" "); 
  display.print(label2);
  display.print(data2,digit2); 
  display.println(post2);    
  display.display();
  }
void OLEDput2data2(int col, int row, String label1, float data1,int digit1, float data2,int digit2,String post2){
  display.setCursor(col, row);
  display.print(label1); 
  display.print(data1,digit1); 
  display.print("/"); 
  display.print(data2,digit2); 
  display.println(post2);    
  display.display();
  }
void OLEDputHeader(int col, int row,String font,int Fsize){
  display.setTextSize(Fsize);
  display.setCursor(col, row); 
  display.println(font);  
  display.display();
  }
void OLEDputCenterText(String text, int y) {
  int textLength = text.length();
  int textWidth = textLength * 6;  // กว้างตัวละ 6 พิกเซล
  int x = (128 - textWidth) / 2;

  display.setCursor(x, y);
  display.print(text);
}
