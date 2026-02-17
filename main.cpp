/**
 * @file      MinimalPowersExample.ino
 * @author    Lewis He (lewishe@outlook.com)
 * @license   MIT
 * @copyright Copyright (c) 2022  Shenzhen Xin Yuan Electronic Technology Co., Ltd
 * @date      2022-09-16
 * 
 * https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/system/sleep_modes.html
 */
//  * DS3231 SQW pin mode settings  //Nuevos valores
//  * enum Ds3231SqwPinMode {
//   DS3231_SquareWave1Hz_Bat = 0x48,  /**<  1Hz square wave */
//   DS3231_OFF_Bat = 0x58            /**< Off */
//  };*/
//
// uint8_t RTC_DS3231::readSqwPinMode(){ //Modificada
// uint8_t mode;
//   mode = read_register(DS3231_CONTROL);
//   return mode;
// }

#include <Arduino.h>
#define XPOWERS_CHIP_AXP2102
#include "XPowersLib.h"
#include "utilities.h"
#include "SPI.h"
#include <Wire.h>
#include "RTClib.h"
#include <ESP32Time.h>
#include <OneWire.h>
#include <driver/adc.h>
#include <FS.h>
#include <SD_MMC.h>
#include <esp_bt.h>
#include <esp_wifi.h>
#include "esp_log.h"
#include <WiFi.h>
#include "time.h"
#include <PubSubClient.h>


// Define deep sleep options
esp_sleep_wakeup_cause_t wakeup_reason;

//TIME OUT SENSOR suelo
#define TIME_OUT_SENSOR 2000

//Struct to access the real time clock (RTC) DS3231
RTC_DS3231 rtc3231;
//Struct and variables to access the micrcontroller internal RTC and DS3231
ESP32Time rtc;
DateTime now_ini;
DateTime now;
struct tm timeinfo_ini;
struct tm timeinfo_ini_old;
struct tm timeinfo_wakeup;
String timeinfo_wakeup_day;
#define Periodo_muestreo_normal 5
uint64_t uS_TO_S_FACTOR = 1000000; 


// Change these values with the current values of the time to be saved in the RTC DS3231 
#define ADJUST 0
byte seconds = 00;
byte minutes = 9;
byte hours = 15;

byte day = 31;
byte month = 10;
int year = 2023;

// Variables for files
String fich_log="/logfile.txt";
String file_name; 

// Variables for the PMU
XPowersPMU  PMU;
bool  pmu_flag = false;
uint32_t loopMillis;


// WIFI ssid pass 
const char* ssid1 = "Bender";
const char* password1 =  "eco4rupa";
#define TIMEOUT_WIFI 20000  // 20 segundos
#define TIMEOUT_MQTT 1000   // 1 segundo


// Mqtt server
WiFiClient espClient;
PubSubClient client(espClient);
const char* mqtt_server = "demo.thingsboard.io";
const char *mqtt_username = "MVhFECkF7S30nUDUD52y";
const char *mqtt_password = "";
const int mqtt_port = 1883;
const char *topic = "v1/devices/me/telemetry";
const char *data = "{\"sensors\":[\"NPK1\",\" BAT1 \",\" CLK1 \"],\" NPK1 \" : {\" t \" : 0, \"h\" : :296, \" ce \" : 0, \" ph \" : 30, \" n \" : 0, \" p \" : 0, \" k \" : 0}, \" BAT1 \" : {\" bat \" : 3975}, \" CLK1 \" : {\" clk \" : \" 2023 - 07 - 25T01 : 10 : 38 \"}}";
bool boolcallback;
String dataString;


void getPsmTimer();
bool timer_init(void);
bool timer_start(void);
bool configure_time(void);
bool imprime_hora(void);
uint32_t calcula_offset(void);
bool appendFile(const char *path, const char *message);
bool readFile(const char *path);
void buscar_sensor(void);
void print_wakeup_reason();
bool wifi_mqtt_connect();
void configure_power(void);
bool logData(bool connection);

String getBattVoltage;



void setup()
{
        String cad;
        esp_wifi_stop();
        esp_bt_controller_disable();

        delay(5000);

        Serial.begin(115200);

       /* while(1){
        Serial.println("Booting...");
        delay(1000);
        }*/
        //Print the wakeup reason for ESP32
        print_wakeup_reason();

        /*****
         *  step 1 : Initialize power chip,
         *  turn on modem and gps antenna power channel
        *****/
        if (!PMU.begin(Wire, AXP2101_SLAVE_ADDRESS, I2C_SDA, I2C_SCL)) {
            while (1) {
                delay(5000);
                Serial.println("Failed to initialize power.....");
            }
        }
        else Serial.printf("getID:0x%x\n", PMU.getChipID());

        // Set the minimum common working voltage of the PMU VBUS input, below this value will turn off the PMU
        PMU.setVbusVoltageLimit(XPOWERS_AXP2101_VBUS_VOL_LIM_3V88);
        // Set the maximum current of the PMU VBUS input,higher than this value will turn off the PMU
        PMU.setVbusCurrentLimit(XPOWERS_AXP2101_VBUS_CUR_LIM_1500MA);

        // Set VSY off voltage as 2600mV , Adjustment range 2600mV ~ 3300mV
        PMU.setSysPowerDownVoltage(2600);

        // DCDCx 85% low voltage turn Off PMIC function
        PMU.disableDC5LowVoltageTurnOff();
        PMU.disableDC4LowVoltageTurnOff();
        PMU.disableDC4LowVoltageTurnOff();
        PMU.disableDC4LowVoltageTurnOff();
        PMU.disableDC4LowVoltageTurnOff();

        // Power off conditions disabled
        PMU.disableOverTemperaturePowerOff();

        // Disable Long Press Shutdown
        PMU.disablePwrOnOverVolOffLevelPowerOff();

        // Set LongPress as restart
        // PMU.enablePwrOffSelectFunction();

        // Enable Fast PowerOn
        PMU.enableFastPowerOn();

        // TS Pin detection must be disable, otherwise it cannot be charged
        PMU.disableTSPinMeasure();

        /*****
         * step 2 : Enable internal ADC detection
        *****/
        PMU.enableBattDetection();
        PMU.enableVbusVoltageMeasure();
        PMU.enableBattVoltageMeasure();
        PMU.enableSystemVoltageMeasure();
        
        /*****
         * step 3 : Set PMU Charger params
        *****/
        // Set the precharge charging current
        PMU.setPrechargeCurr(XPOWERS_AXP2101_PRECHARGE_50MA);
        // Set constant current charge current limit
        PMU.setChargerConstantCurr(XPOWERS_AXP2101_CHG_CUR_200MA);
        // Set stop charging termination current
        PMU.setChargerTerminationCurr(XPOWERS_AXP2101_CHG_ITERM_25MA);
        // Set charge cut-off voltage
        PMU.setChargeTargetVoltage(XPOWERS_AXP2101_CHG_VOL_4V2);

        /*****
         * step 4 : Set PMU pwrkey params
        *****/

        // Set the button power-on press time
        PMU.setPowerKeyPressOnTime(XPOWERS_POWERON_128MS);
        Serial.println("PowerKeyPressOnTime:128 Ms");

        /*****
         * step 5 : State information
        *****/
        Serial.println();
        Serial.print("IsCharging:"); Serial.println(PMU.isCharging() ? "Yes" : "No");
        Serial.print("IsVbusIn:"); Serial.println(PMU.isVbusIn() ? "Yes" : "No");
        getBattVoltage = (String)PMU.getBattVoltage();
        Serial.print("GetBattVoltage:"); Serial.print(getBattVoltage); Serial.println("mV");
        PMU.setChargingLedMode(XPOWERS_CHG_LED_ON);

        /*****
         * step 6 : State information
        *****/

        PMU.disableGauge();
        PMU.disableIRQ(XPOWERS_AXP2101_ALL_IRQ);
        PMU.disableWatchdog();
        PMU.disableTemperatureMeasure();
        PMU.disableBLDO1();
        PMU.disableBLDO2();

        PMU.disableDC2();
        PMU.disableDC3();
        PMU.disableDC4();
        PMU.disableDC5();

        PMU.disableALDO1();
        PMU.disableALDO2();
        PMU.disableALDO3();
        PMU.disableALDO4();

        PMU.disableDLDO1();
        PMU.disableDLDO2();
        PMU.disableCPUSLDO();

        /* while(PMU.isCharging()){
            Serial.println("Charging...");
            getBattVoltage = (String)PMU.getBattVoltage();
            Serial.print("GetBattVoltage:"); Serial.print(getBattVoltage); Serial.println("mV");
            PMU.setChargingLedMode(XPOWERS_CHG_LED_ON);
            delay(1000);
            PMU.setChargingLedMode(XPOWERS_CHG_LED_OFF);
            delay(1000);
        }*/
}


void loop()
{
        uint32_t offset;
        uint8_t retries = 0;
        String cad;
        bool connection = false;

        if((PMU.getBattVoltage()>3700) || PMU.isVbusIn()){

            //Set the working voltage of the RTC and sensors, please do not modify the parameters
            PMU.setDC5Voltage(3300);    //RTC main power channel 2700~ 3400V
            PMU.enableDC5();

            //Set the working voltage of the sdcard, please do not modify the parameters, SD Card VDD 3300
            PMU.setALDO3Voltage(3300);   
            PMU.enableALDO3();

            SD_MMC.setPins(SDMMC_CLK, SDMMC_CMD, SDMMC_DATA);   //set sdcard pin use 1-bit mode

            while (!SD_MMC.begin("/sdcard", true)) {
                Serial.println("Card Mount Failed");
                delay(2000);
            }

        
            delay(20000);

            if(!logData(connection)){
                cad = "Logdata error!!!\n"; 
                Serial.print(cad);
                appendFile(fich_log.c_str(),cad.c_str());
            }
            else{
                connection = wifi_mqtt_connect();

                unsigned long previous;
                previous = millis();
                boolcallback = true;
                while(((millis() - previous) < TIMEOUT_MQTT) && boolcallback){
                    client.loop();
                }

                Serial.println("Timeout Client.");
            
                WiFi.disconnect();
                esp_wifi_stop();
            }

            offset = 3000;
            Serial.print("Offset: ");
            Serial.println(offset);

            // if(PMU.getBattVoltage()<3700){
            //     if(timer_start())
            //         Serial.println("Timer 1Hz starts.");
            //     else
            //         Serial.println("Timer 1Hz error.");
            // }

            //Remove voltage for RTC, sensors and SD
            SD_MMC.end();
            PMU.disableALDO3();
            PMU.disableDC5();

        }
        else {
            Serial.println("Battery low, offset 300.");
            offset = 300;
            // if(timer_start())
            //         Serial.println("Timer 1Hz starts.");
            //     else
            //         Serial.println("Timer 1Hz error.");
        }
            
        // PMU.setChargingLedMode(XPOWERS_CHG_LED_OFF);
        // esp_sleep_enable_timer_wakeup(offset * uS_TO_S_FACTOR);
        // esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_OFF);
        // esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_SLOW_MEM, ESP_PD_OPTION_OFF);
        // esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_FAST_MEM, ESP_PD_OPTION_OFF);
        // esp_deep_sleep_start(); 
}
float sensores[7];
bool logData(bool connection) 
{  

        uint8_t k, l, indice, car[19];
        unsigned long previous;
        unsigned long timeout = TIME_OUT_SENSOR; 
        String minutos;
        String buf_data[4];
        String cadena;
        const byte ec[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x07, 0x04, 0x08};
        
        // Starting sampling
        Serial2.begin(4800, SERIAL_8N1, RS485_RXD_PIN, RS485_TXD_PIN);
        pinMode(RS485_DIR2, OUTPUT);
        pinMode(RS485_DIR1, OUTPUT);
        digitalWrite(RS485_DIR2, HIGH);
        digitalWrite(RS485_DIR1, HIGH);

        Serial.println("Sampling...");
        Serial.print("GetBattVoltage: "); 
        Serial.print(getBattVoltage); 
        Serial.println(" mV");  
        delay(100);

        
        for (k=0; k<8; k++) {
            Serial2.write(ec[k]);
            Serial2.flush();     
        }
        delay(1);
        digitalWrite(RS485_DIR2, LOW);
        digitalWrite(RS485_DIR1, LOW);


         k = 0;
        indice = 0;
        previous = millis();
        Serial.print("Trama: ");
        do{
            if(Serial2.available() != 0){   
                //Check the answer in the serial port
                car[k] = Serial2.read();
                Serial.print(car[k]);
                Serial.print(" ");
                if(car[k]==1) indice = 1;
                if(indice) k++;
            }
            //Error in timeout
            if(millis() < previous) previous = millis();
        // Wait until the time-out
        }while((k < 19) && ((millis() - previous) < timeout));   

        Serial.println(" ");
        digitalWrite(RS485_DIR2, HIGH);
        digitalWrite(RS485_DIR1, HIGH);

        for(l=0; l<k; l++){
            cadena = "";
            cadena = String(car[l]) + " "; 
            Serial.print(cadena);
            appendFile(fich_log.c_str(),cadena.c_str());
        }

        Serial.println("");
        if(k!=19) {
            String cadena = "Timeout data error!!!\nNumero de elementos: " + String(k) + "\n"; 
            Serial.print(cadena);
            appendFile(fich_log.c_str(),cadena.c_str());
            return(false);
        }


        Serial.print("Humidity: ");
        sensores[1] = ((car[3] << 8) | car[4]);
        sensores[1] = (sensores[1] * 0.1);
        Serial.print(sensores[1]);
        Serial.println("%");

        Serial.print("Temperature: ");
        sensores[0] = ((car[5] << 8) | car[6]);
        sensores[0] = (sensores[0] * 0.1);
        Serial.print(sensores[0]);
        Serial.println(" °C");

        Serial.print("Conductivity: ");
        sensores[2] = (car[7] << 8) | car[8];
        Serial.print(sensores[2]);
        Serial.println(" uS/cm");

        Serial.print("PH: ");
        sensores[3] = ((car[9] << 8) | car[10]);
        sensores[3] = (sensores[3] * 0.1);
        Serial.println(sensores[3]);

        Serial.print("Nitrogen (N): ");
        sensores[4] = (car[11] << 8) | car[12];
        Serial.print(sensores[4]);
        Serial.println(" mg/kg");

        Serial.print("Phosphorus (P): ");
        sensores[5] = (car[13] << 8) | car[14];
        Serial.print(sensores[5]);
        Serial.println(" mg/kg");

        Serial.print("Potassium (K): ");
        sensores[6] = (car[15] << 8) | car[16];
        Serial.print(sensores[6]);
        Serial.println(" mg/kg");

        if (timeinfo_wakeup.tm_min <9) minutos = "0"+String(timeinfo_wakeup.tm_min);
        else minutos = String(timeinfo_wakeup.tm_min);
        
        dataString = "";
        dataString += (String)sensores[0] +  "," + (String)sensores[1] + "," + (String)sensores[2] + "," + (String)sensores[3] +  "," + (String)sensores[4] +  "," + (String)sensores[5] +  "," + (String)sensores[6] +  "," + (String)getBattVoltage + "," + String(timeinfo_wakeup.tm_hour)  + ":" + minutos;

        Serial.println(dataString);

        file_name ="/N2";
        file_name+= rtc.getTime("%F");
        file_name+= ".csv";

        Serial.print("Data fle: ");
        Serial.println(file_name);

        // We open the file that will be in the SD, if it is not created c.c_str()
        bool a = appendFile(file_name.c_str(),dataString.c_str());
        bool b = appendFile(fich_log.c_str(),file_name.c_str());
        bool c = appendFile(fich_log.c_str(),dataString.c_str());

        dataString = "{\"sensors\":[\"NPK1\",\"BAT1\",\"CLK1\"],\"NPK1\":{\"t\":";
        dataString += (String)(sensores[0]);
        dataString += ", \"h\":";
        dataString += (String)(sensores[1]);
        dataString += ",\"ce\":";
        dataString += (String)(sensores[2]);
        dataString += ",\"ph\":";
        dataString += (String)(sensores[3]);
        dataString += ",\"n\":";
        dataString += (String)(sensores[4]);
        dataString += ",\"p\":";
        dataString += (String)(sensores[5]);
        dataString += ",\"k\":";
        dataString += (String)(sensores[6]);
        dataString += "},\"BAT1\":{\"bat\":";
        dataString += (String)getBattVoltage;
        dataString += "},\"CLK1\":\"";
        dataString += rtc.getTime("%F");
        dataString += "T";
        dataString += rtc.getTime("%T");
        dataString += "\"}";
        Serial.println(dataString);

        return(a && b && c);
}



bool timer_start(void)
{
        // Ds3231SqwPinMode mode = DS3231_SquareWave1kHz;

        Wire1.begin(SDA_2, SCL_2, 100000);
        if (!rtc3231.begin(&Wire1)) return(false);
     
        rtc3231.clearAlarm(1);
        rtc3231.clearAlarm(2);
        rtc3231.disableAlarm(1);
        rtc3231.disableAlarm(2);

        //rtc3231.setAlarm1(0, 0, 0, 1, DS3231_MATCH_H_M_S);
        rtc3231.writeSqwPinMode(DS3231_SquareWave1Hz_Bat);

        Serial.println("DS3231 square wave pin mode:");
        Serial.println(rtc3231.readSqwPinMode());

        delay(10000);

        Wire1.end();
        pinMode(SDA_2, INPUT);
        pinMode(SCL_2, INPUT);
        return(true);
}



bool appendFile(const char *path, const char *message)
{        
        File file = SD_MMC.open(path, FILE_APPEND);
        if (!file) {
            Serial.println("Failed to open file for appending");
            return(false);
        }
        if (!file.println(message)) {
            Serial.println("Append failed");
        }
        file.flush();
        file.close();
        return(true);
}


//Function that prints the reason by which ESP32 has been awaken from sleep
void print_wakeup_reason()
{
        wakeup_reason = esp_sleep_get_wakeup_cause();
        switch(wakeup_reason)
        {
                case ESP_SLEEP_WAKEUP_EXT0:     Serial.println("Wakeup caused by external signal using RTC_IO"); break;
                case ESP_SLEEP_WAKEUP_EXT1:     Serial.println("Wakeup caused by external signal using RTC_CNTL"); break;
                case ESP_SLEEP_WAKEUP_TIMER:    Serial.println("Wakeup caused by timer"); break;
                case ESP_SLEEP_WAKEUP_TOUCHPAD: Serial.println("Wakeup caused by touchpad"); break;
                case ESP_SLEEP_WAKEUP_ULP:      Serial.println("Wakeup caused by ULP program"); break;
                default:                        Serial.println("Wakeup was not caused by deep sleep"); break;
        }
}

void callback(char *topic, byte *payload, unsigned int length) 
{
        String cadena;
        bool a;

        cadena = "Message arrived in topic: \n";
        Serial.print(cadena);
        a = appendFile(fich_log.c_str(),cadena.c_str());

        cadena = (String)(topic)+"\n";
        Serial.print(cadena);
        a = appendFile(fich_log.c_str(),cadena.c_str());

        cadena = "Message:\n";
        Serial.print(cadena);
        a = appendFile(fich_log.c_str(),cadena.c_str());

        for (int i = 0; i < length; i++) {
            Serial.print((char) payload[i]);
            //bool a = appendFile(fich_log.c_str(),cadena.c_str());
        }
        cadena = "\n-----------------------\n";
        Serial.print(cadena);
        a = appendFile(fich_log.c_str(),cadena.c_str());
        boolcallback = false;
}


uint8_t counter=0;


bool wifi_mqtt_connect()
{
        unsigned long previous;
        String cadena;
        bool a;

        WiFi.mode(WIFI_STA);
        WiFi.begin(ssid1, password1);
        cadena = "Connecting to WiFi.\n";
        Serial.print(cadena);
        //a = appendFile(fich_log.c_str(),cadena.c_str());

        previous = millis();
        while (WiFi.status() != WL_CONNECTED){
            if(millis() < previous) previous = millis();
            if((millis() - previous) > TIMEOUT_WIFI){
                    cadena = "Timeout Wifi connection.\n";
                    Serial.print(cadena);
                    bool a = appendFile(fich_log.c_str(),cadena.c_str());
                    return(false);
            }
        }

        cadena = "Connected to WiFi.\n";
        Serial.print(cadena);
        //a = appendFile(fich_log.c_str(),cadena.c_str());

        cadena = "Gateway IP address: \n";
        Serial.print(cadena);
        //a = appendFile(fich_log.c_str(),cadena.c_str());

        cadena = WiFi.gatewayIP().toString() + "\n";
        Serial.println(cadena);
        //a = appendFile(fich_log.c_str(),cadena.c_str());

        client.setServer(mqtt_server, mqtt_port); //WiFi.gatewayIP(),mqtt_port);
        client.setCallback(callback);


        previous = millis();
        while (!client.connected()) {
            cadena = "Attempting MQTT connection.\n";
            Serial.print(cadena);
            //a = appendFile(fich_log.c_str(),cadena.c_str());
            String client_id = "Esp32-client-";
            client_id += String(WiFi.macAddress());
            if (client.connect("ESP32Client", mqtt_username, mqtt_password)) { 

                    cadena = "Connected.\n";
                    Serial.print(cadena);
            //        a = appendFile(fich_log.c_str(),cadena.c_str());
            } else {
                    cadena = "Failed, rc = " + (String)(client.state()) + " try again in 5 seconds.\n";
                    Serial.print(cadena);
            //        a = appendFile(fich_log.c_str(),cadena.c_str());
                    delay(5000);
            }
            if(millis() < previous) previous = millis();
            if((millis() - previous) > TIMEOUT_WIFI){
                    cadena = "Timeout Mqtt connection.\n";
                    Serial.print(cadena);
            //        a = appendFile(fich_log.c_str(),cadena.c_str());
                    return(false);
            }
        }
        dataString = "{";
        dataString += "\"temperature\":" + String(sensores[0]) + ",";
        dataString += "\"humidity\":" + String(sensores[1]) + ",";
        dataString += "\"conductivity\":" + String(sensores[2]) + ",";
        dataString += "\"ph\":" + String(sensores[3]) + ",";
        dataString += "\"n\":" + String(sensores[4]) + ",";
        dataString += "\"p\":" + String(sensores[5]) + ",";
        dataString += "\"k\":" + String(sensores[6]) + ",";
        dataString += "\"battery\":" + String(getBattVoltage) + ",";
        dataString += "\"time\":\"" + rtc.getTime("%F %T") + "\"";
        dataString += "}";

        client.publish("v1/devices/me/telemetry", dataString.c_str());

        cadena = "MQTT message sent.\n";
        Serial.print(cadena);
        client.disconnect();
        cadena = "MQTT client disconnected.\n";
        Serial.print(cadena);
        WiFi.disconnect();
        cadena = "WiFi disconnected.\n";
        Serial.print(cadena);

        return(true);
}