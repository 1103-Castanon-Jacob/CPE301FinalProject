/*
  CPE 301 Final Project
  Final Project Group 43
  Jake Castanon
*/

#include <LiquidCrystal.h>
#include <DHT.h>
#include <Wire.h>
#include <RTClib.h>

struct Debounce{
  bool lastRaw;
  bool stable;
  unsigned long changedAt;
};

//User settings
#define LCD_PERIOD_MS      60000UL
#define SENSOR_PERIOD_MS   2500UL
#define DEBOUNCE_MS        50UL
#define START_LOCKOUT_MS   200UL
#define SENSOR_FAIL_LIMIT  3        //consecutive bad reads before ERROR
#define THRESH_MIN_C       15       //potentiometer fully counter-clockwise
#define THRESH_MAX_C       35       //potentiometer fully clockwise
#define HYSTERESIS_C       0
#define FORCE_SET_RTC      0
#define RTC_IS_DS3231      0

//Pin map
#define LED_OFF_BIT      PA0   //pin 22  yellow LED
#define LED_IDLE_BIT     PA1   //pin 23  green LED
#define LED_ACTIVE_BIT   PA2   //pin 24  blue LED
#define LED_ERROR_BIT    PA3   //pin 25  red LED
#define FAN_EN_BIT       PA4   //pin 26  L293D pin 1
#define FAN_IN1_BIT      PA5   //pin 27  L293D pin 2
#define FAN_IN2_BIT      PA6   //pin 28  L293D pin 7
#define BUZZER_BIT       PA7   //pin 29  active buzzer
#define LED_MASK ((1 << LED_OFF_BIT) | (1 << LED_IDLE_BIT) | (1 << LED_ACTIVE_BIT) | (1 << LED_ERROR_BIT))

//Buttons
#define BTN_ON_BIT       PE4   //pin 2
#define BTN_OFF_BIT      PE5   //pin 3
#define BTN_RESET_BIT    PG5   //pin 4

#define POT_CHANNEL      0
#define DHT_PIN          7     //DHT11

//LCD
LiquidCrystal lcd(30, 31, 32, 33, 34, 35);
DHT dht(DHT_PIN, DHT11);

#if RTC_IS_DS3231
RTC_DS3231 rtc;
#define RTC_LOST() (rtc.lostPower())
#else
RTC_DS1307 rtc;
#define RTC_LOST() (!rtc.isrunning())
#endif

//States
enum {STATE_OFF = 0, STATE_IDLE, STATE_ACTIVE, STATE_ERROR};
const char *const STATE_NAME[] = {"OFF", "IDLE", "ACTIVE", "ERROR"};

volatile uint8_t systemState   = STATE_OFF;
volatile bool    startRequested = false;

bool fanRunning   = false;
bool rtcOk        = false;
bool haveReading  = false;
bool lcdNeedsData = false;

int  tempC       = 0;
int  humidity    = 0;
int  thresholdC  = THRESH_MIN_C;
uint8_t failCount = 0;

unsigned long lastSensorMs = 0;
unsigned long lastLcdMs    = 0;


void uartInit(unsigned long baud){
  UCSR0A = 0;
  UCSR0B = (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
  UBRR0  = (uint16_t)((F_CPU / 16UL / baud) - 1);
}

void uartPutc(char c){
  while (!(UCSR0A & (1 << UDRE0))){}
  UDR0 = c;
}

void uartPrint(const char *s){
  while (*s) uartPutc(*s++);
}

void uartPrintInt(int v){
  char buf[7];
  uint8_t i = 0;
  if (v < 0) {uartPutc('-'); v = -v;}
  if (v == 0) {uartPutc('0'); return;}
  while (v > 0) {buf[i++] = '0' + (v % 10); v /= 10;}
  while (i > 0) uartPutc(buf[--i]);
}

void uartPrint2(uint8_t v){
  uartPutc('0' + (v / 10));
  uartPutc('0' + (v % 10));
}


void adcInit(){
  ADMUX  = (1 << REFS0);
  ADCSRB = 0;
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
  DIDR0 |= (1 << ADC0D);
}

uint16_t adcRead(uint8_t ch){
  ADMUX   = (ADMUX & 0xE0) | (ch & 0x07);
  ADCSRB &= ~(1 << MUX5);
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)){}
  return ADC;
}


void readThreshold() {
  uint16_t raw = adcRead(POT_CHANNEL);
  thresholdC = THRESH_MIN_C + (int)(((long)raw * (THRESH_MAX_C - THRESH_MIN_C)) / 1023L);
}


//Logging
void logTimestamp(){
  uartPutc('[');
  if (rtcOk){
    DateTime t = rtc.now();
    uartPrintInt(t.year());  uartPutc('-');
    uartPrint2(t.month());   uartPutc('-');
    uartPrint2(t.day());     uartPutc(' ');
    uartPrint2(t.hour());    uartPutc(':');
    uartPrint2(t.minute());  uartPutc(':');
    uartPrint2(t.second());
  } else{
    uartPrint("RTC unavailable");
  }
  uartPrint("] ");
}

void logLine(const char *msg){
  logTimestamp();
  uartPrint(msg);
  uartPrint("\r\n");
}

void logValues(){
  uartPrint("Temp=");
  if (haveReading){
    uartPrintInt(tempC);
    uartPrint("C Hum=");
    uartPrintInt(humidity);
    uartPutc('%');
  } else{
    uartPrint("--C Hum=--%");
  }
  uartPrint(" Threshold=");
  uartPrintInt(thresholdC);
  uartPutc('C');
}

void logTransition(uint8_t from, uint8_t to, const char *reason){
  logTimestamp();
  uartPrint("STATE ");
  uartPrint(STATE_NAME[from]);
  uartPrint(" -> ");
  uartPrint(STATE_NAME[to]);
  uartPrint(" (");
  uartPrint(reason);
  uartPrint(") ");
  logValues();
  uartPrint("\r\n");
}

void logReading(){
  logTimestamp();
  uartPrint("READING State=");
  uartPrint(STATE_NAME[systemState]);
  uartPutc(' ');
  logValues();
  uartPrint(" Fan=");
  uartPrint(fanRunning ? "ON" : "OFF");
  uartPrint("\r\n");
}


// Outputs
void setFan(bool on){
  if (on){
    PORTA |=  (1 << FAN_IN1_BIT);
    PORTA &= ~(1 << FAN_IN2_BIT);
    PORTA |=  (1 << FAN_EN_BIT);
  } else{
    PORTA &= ~((1 << FAN_EN_BIT) | (1 << FAN_IN1_BIT) | (1 << FAN_IN2_BIT));
  }
  if (on != fanRunning){
    fanRunning = on;
    logLine(on ? "FAN ON" : "FAN OFF");
  }
}

void setBuzzer(bool on){
  if (on) PORTA |=  (1 << BUZZER_BIT);
  else    PORTA &= ~(1 << BUZZER_BIT);
}

//LCD
void lcdLine(uint8_t row, const char *text){
  lcd.setCursor(0, row);
  uint8_t i = 0;
  while (text[i] && i < 16) {lcd.write(text[i]); i++;}
  while (i < 16) {lcd.write(' '); i++;}
}

void updateLCD(){
  char line[17];
  switch (systemState){
    case STATE_OFF:
      lcdLine(0, "System OFF");
      lcdLine(1, "");
      break;
    case STATE_IDLE:
    case STATE_ACTIVE:
      if (haveReading) snprintf(line, sizeof(line), "Temp:%dC Hum:%d%%", tempC, humidity);
      else             snprintf(line, sizeof(line), "Temp:--C Hum:--%%");
      lcdLine(0, line);
      lcdLine(1, (systemState == STATE_IDLE) ? "System IDLE" : "System ACTIVE");
      break;
    case STATE_ERROR:
      lcdLine(0, "SENSOR ERROR!");
      lcdLine(1, "Press RESET");
      break;
  }
}


//States
void applyState(uint8_t s){
  PORTA &= ~LED_MASK;
  switch (s){
    case STATE_OFF:    PORTA |= (1 << LED_OFF_BIT);    setFan(false); setBuzzer(false); break;
    case STATE_IDLE:   PORTA |= (1 << LED_IDLE_BIT);   setFan(false); setBuzzer(false); break;
    case STATE_ACTIVE: PORTA |= (1 << LED_ACTIVE_BIT); setFan(true);  setBuzzer(false); break;
    case STATE_ERROR:  PORTA |= (1 << LED_ERROR_BIT);  setFan(false); setBuzzer(true);  break;
  }
  updateLCD();
}

void enterState(uint8_t next, const char *reason){
  uint8_t prev = systemState;
  bool startMonitoring = (next == STATE_IDLE && (prev == STATE_OFF || prev == STATE_ERROR));

  if (startMonitoring){
    haveReading = false;
    failCount   = 0;
    readThreshold();
  }

  logTransition(prev, next, reason);
  systemState = next;

  if (startMonitoring){
    lcdNeedsData = true;
    lastSensorMs = millis() - SENSOR_PERIOD_MS;
    lastLcdMs    = millis();
  }
  applyState(next);
}


//Sensors
void monitorSensors(){
  //Threshold from the potentiometer
  readThreshold();

  //Temperature and humidity from the DHT11
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  bool valid = !isnan(t) && !isnan(h) && t >= 0.0f && t <= 50.0f;

  if (!valid){
    failCount++;
    logTimestamp();
    uartPrint("DHT11 read failed (");
    uartPrintInt(failCount);
    uartPutc('/');
    uartPrintInt(SENSOR_FAIL_LIMIT);
    uartPrint(")\r\n");
    if (failCount >= SENSOR_FAIL_LIMIT){
      enterState(STATE_ERROR, "sensor failure");
    }
    return;
  }

  failCount   = 0;
  tempC       = (int)(t + 0.5f);
  humidity    = (int)(h + 0.5f);
  haveReading = true;

  if (systemState == STATE_IDLE && tempC >= thresholdC){
    enterState(STATE_ACTIVE, "temp >= threshold");
  } else if (systemState == STATE_ACTIVE && tempC < (thresholdC - HYSTERESIS_C)){
    enterState(STATE_IDLE, "temp < threshold");
  } else if (lcdNeedsData){
    updateLCD();
    logReading();
  }

  if (lcdNeedsData){
    lcdNeedsData = false;
    lastLcdMs = millis();
  }
}

//Buttons
Debounce dbOff   = {false, false, 0 };
Debounce dbReset = {false, false, 0 };

inline bool offButtonRaw()   {return !(PINE & (1 << BTN_OFF_BIT));}
inline bool resetButtonRaw() {return !(PING & (1 << BTN_RESET_BIT));}

bool pressedEdge(Debounce &d, bool rawPressed){
  unsigned long now = millis();
  if (rawPressed != d.lastRaw){
    d.lastRaw = rawPressed;
    d.changedAt = now;
  }
  if ((now - d.changedAt) >= DEBOUNCE_MS && d.stable != d.lastRaw){
    d.stable = d.lastRaw;
    return d.stable;
  }
  return false;
}


void onStartISR(){
  static unsigned long lastPress = 0;
  unsigned long now = millis();
  if (systemState == STATE_OFF && (now - lastPress) > START_LOCKOUT_MS){
    startRequested = true;
    lastPress = now;
  }
}


void setup(){

  DDRA  = 0xFF;
  PORTA = 0x00;

  DDRE  &= ~((1 << BTN_ON_BIT) | (1 << BTN_OFF_BIT));
  PORTE |=  ((1 << BTN_ON_BIT) | (1 << BTN_OFF_BIT));
  DDRG  &= ~(1 << BTN_RESET_BIT);
  PORTG |=  (1 << BTN_RESET_BIT);

  uartInit(9600);
  adcInit();
  lcd.begin(16, 2);
  dht.begin();

  rtcOk = rtc.begin();
  if (rtcOk && (FORCE_SET_RTC || RTC_LOST())){
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  attachInterrupt(digitalPinToInterrupt(2), onStartISR, FALLING);

  logLine("System startup");
  if (!rtcOk) uartPrint("WARNING: RTC not found, check SDA/SCL wiring\r\n");
  applyState(STATE_OFF);
}

void loop(){
  //ON button
  if (startRequested){
    startRequested = false;
    if (systemState == STATE_OFF) enterState(STATE_IDLE, "ON button");
  }

  //OFF button
  if (pressedEdge(dbOff, offButtonRaw()) && systemState != STATE_OFF){
    enterState(STATE_OFF, "OFF button");
  }

  //RESET button
  if (pressedEdge(dbReset, resetButtonRaw()) && systemState == STATE_ERROR){
    enterState(STATE_IDLE, "RESET button");
  }

  //Monitoring
  if (systemState == STATE_IDLE || systemState == STATE_ACTIVE){
    if (millis() - lastSensorMs >= SENSOR_PERIOD_MS){
      lastSensorMs = millis();
      monitorSensors();
    }
  }


  if (systemState == STATE_IDLE || systemState == STATE_ACTIVE){
    if (millis() - lastLcdMs >= LCD_PERIOD_MS){
      lastLcdMs = millis();
      updateLCD();
      logReading();
    }
  }
}